#!/usr/bin/env python3
"""
GD350 — Bancada Real de Simulação 3× Pixhawk em Ethernet (PX4 SITL + Linux NetNS)
=================================================================================

Executa 3 instâncias REAIS do firmware PX4 (GD_sitl_default/bin/px4 com física
6-DOF SIH, IMU/GPS/Baro/Mag, EKF2, ControlAllocator, Logger e sensor_can_publisher),
cada uma isolada em seu próprio Linux Network Namespace conectada a um switch
Ethernet virtual real (br-tmr) com controle de latência/jitter/perda via `tc netem`.

Topologia emulada (idêntica ao hardware):
  Switch br-tmr (192.168.0.1/24 — host + sniffer UDP passivo na porta 14560)
    ├── veth-tmr0 <-> eth0 @ px4_ns0 (192.168.0.10/24) -> PX4 #0 (SYS_PX4_COMM_ID=0)
    ├── veth-tmr1 <-> eth0 @ px4_ns1 (192.168.0.11/24) -> PX4 #1 (SYS_PX4_COMM_ID=1)
    └── veth-tmr2 <-> eth0 @ px4_ns2 (192.168.0.12/24) -> PX4 #2 (SYS_PX4_COMM_ID=2)

Modos de uso (via WSL como root, ou pelo wrapper Windows `run_tmr_bench.ps1`):
  # Rodar suíte completa de testes automatizados + gerar relatório HTML/CSV/ULog:
  python3 tools/tmr_sitl_bench/tmr_bench.py --test all

  # Rodar testes específicos:
  python3 tools/tmr_sitl_bench/tmr_bench.py --test steady,cable_cut,kill_leader,gps_fault

  # Modo interativo (3 Pixhawks rodando ao vivo para você comandar/injetar falhas):
  python3 tools/tmr_sitl_bench/tmr_bench.py --interactive

  # Recompilar GD_sitl antes de rodar:
  python3 tools/tmr_sitl_bench/tmr_bench.py --build --test all
"""

from __future__ import annotations

import argparse
import csv
import datetime
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# ============================================================================
# Layout binário EXATO de sensor_can_publisher.cpp / sensor_can_utils.h / uORB
# ============================================================================

UDP_PORT = 14560
ETH_MSG_TEXT = 0
ETH_MSG_EKF_SCORE = 1
ETH_MSG_LEADER_INFO = 2

# struct EthernetMessage (x86_64 / ARM32):
#   uint32_t sender_id;   (0..3)
#   uint32_t counter;     (4..7)
#   uint64_t timestamp;   (8..15)
#   uint8_t  msg_type;    (16)
#   char     data[128];   (17..144)
#   + 7 bytes trailing pad -> 152 bytes
ETH_HDR_FMT = "<IIQB128s"
ETH_HDR_SIZE = struct.calcsize(ETH_HDR_FMT)  # 145 bytes (+ 7 pad = 152)

# struct EkfScore (sensor_can_utils.h):
#   int32_t  instance_id;     (0..3) + 4 pad
#   uint64_t timestamp_utc;   (8..15)
#   float    vel_test..vel_var (16..39)
#   uint16_t ekf_flags;       (40..41)
#   uint8_t  nav_state;       (42) + 1 pad
#   int32_t  leader_id;       (44..47)
#   int32_t  voted_leader_id; (48..51)
#   uint32_t leader_epoch;    (52..55)
#   float    filtered_score;  (56..59)
EKF_SCORE_FMT = "<i4xQ6fHBx2iIf"

# struct leader_publishable_info_s (LeaderPublishableInfo.msg):
#   uint64_t timestamp, timestamp_sample
#   int32_t  instance_id
#   float    position[3], q[4], velocity[3], angular_velocity[3],
#            position_variance[3], orientation_variance[3], velocity_variance[3]
#   uint8_t  pose_frame, velocity_frame, reset_counter; int8_t quality
LPI_FMT = "<QQi3f4f3f3f3f3f3fBBBb"


def compute_raw_score(
    pos_test: float, hgt_test: float, hdg_test: float, pos_var: float, vel_var: float
) -> float:
    s = 0.0
    for val, w in (
        (pos_test, 1.0),
        (hgt_test, 0.5),
        (hdg_test, 0.5),
        (pos_var, 0.2),
        (vel_var, 0.2),
    ):
        if math.isfinite(val):
            s += w * val
    return s


# ============================================================================
# Estruturas de captura de rede e eventos
# ============================================================================

@dataclass
class WirePacket:
    t_s: float                  # tempo relativo desde o início da captura (s)
    src_ip: str
    sender_id: int
    counter: int
    msg_type: int
    # Campos de ETH_MSG_EKF_SCORE
    raw_score: float = float("nan")
    filtered_score: float = float("nan")
    confirmed_leader: int = -1
    voted_leader: int = -1
    leader_epoch: int = 0
    ekf_flags: int = 0
    pos_test: float = float("nan")
    hgt_test: float = float("nan")
    hdg_test: float = float("nan")
    # Campos de ETH_MSG_LEADER_INFO
    lpi_pos: Tuple[float, float, float] = (float("nan"), float("nan"), float("nan"))
    lpi_q: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    # Texto
    text: str = ""


@dataclass
class BenchEvent:
    t_s: float
    label: str
    kind: str = "info"  # info | fault | recovery | phase


@dataclass
class TestVerdict:
    name: str
    passed: bool
    summary: str
    metrics: Dict[str, float] = field(default_factory=dict)


# ============================================================================
# Gerenciador de Rede Virtual Linux (Switch br-tmr + 3 Namespaces + tc netem)
# ============================================================================

class VirtualEthernetSwitch:
    BRIDGE = "br-tmr"
    HOST_IP = "192.168.0.1/24"

    def __init__(self, delay_ms: float = 1.0, jitter_ms: float = 0.5, loss_pct: float = 0.0):
        self.delay_ms = delay_ms
        self.jitter_ms = jitter_ms
        self.loss_pct = loss_pct
        self.link_up = {0: True, 1: True, 2: True}

    @staticmethod
    def _run(cmd: List[str], check: bool = True) -> subprocess.CompletedProcess:
        return subprocess.run(cmd, check=check, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    def setup(self) -> None:
        self.teardown()
        self._run(["ip", "link", "add", self.BRIDGE, "type", "bridge"])
        self._run(["ip", "addr", "add", self.HOST_IP, "dev", self.BRIDGE])
        self._run(["ip", "link", "set", self.BRIDGE, "up"])

        for i in range(3):
            ns = f"px4_ns{i}"
            vh = f"veth-tmr{i}"
            ip_cidr = f"192.168.0.{10 + i}/24"

            self._run(["ip", "netns", "add", ns])
            self._run(["ip", "link", "add", vh, "type", "veth", "peer", "name", "eth0", "netns", ns])
            self._run(["ip", "link", "set", vh, "master", self.BRIDGE])
            self._run(["ip", "link", "set", vh, "up"])

            self._run(["ip", "netns", "exec", ns, "ip", "link", "set", "lo", "up"])
            self._run(["ip", "netns", "exec", ns, "ip", "addr", "add", ip_cidr, "broadcast", "192.168.0.255", "dev", "eth0"])
            self._run(["ip", "netns", "exec", ns, "ip", "link", "set", "eth0", "up"])
            self._run(["ip", "netns", "exec", ns, "ip", "route", "add", "default", "via", "192.168.0.1", "dev", "eth0"], check=False)

            self.set_netem(i, self.delay_ms, self.jitter_ms, self.loss_pct)
            self.link_up[i] = True

        print(
            f"[NET] Switch virtual '{self.BRIDGE}' pronto: 3 Pixhawks em 192.168.0.10..12 "
            f"(delay={self.delay_ms}ms ±{self.jitter_ms}ms, loss={self.loss_pct}%)"
        )

    def teardown(self) -> None:
        for i in range(3):
            self._run(["ip", "link", "del", f"veth-tmr{i}"], check=False)
            self._run(["ip", "netns", "del", f"px4_ns{i}"], check=False)
        self._run(["ip", "link", "set", self.BRIDGE, "down"], check=False)
        self._run(["ip", "link", "del", self.BRIDGE], check=False)

    def cut_cable(self, idx: int) -> None:
        self._run(["ip", "link", "set", f"veth-tmr{idx}", "down"])
        self.link_up[idx] = False
        print(f"[NET] Cabo Ethernet PX4 #{idx} DESCONECTADO (veth-tmr{idx} DOWN)")

    def replug_cable(self, idx: int) -> None:
        self._run(["ip", "link", "set", f"veth-tmr{idx}", "up"])
        self.link_up[idx] = True
        print(f"[NET] Cabo Ethernet PX4 #{idx} RECONECTADO (veth-tmr{idx} UP)")

    def set_netem(self, idx: int, delay_ms: float, jitter_ms: float, loss_pct: float) -> None:
        vh = f"veth-tmr{idx}"
        if delay_ms <= 0 and loss_pct <= 0:
            self._run(["tc", "qdisc", "del", "dev", vh, "root"], check=False)
            return
        cmd = ["tc", "qdisc", "replace", "dev", vh, "root", "netem"]
        if delay_ms > 0:
            cmd += ["delay", f"{delay_ms}ms"]
            if jitter_ms > 0:
                cmd += [f"{jitter_ms}ms"]
        if loss_pct > 0:
            cmd += ["loss", f"{loss_pct}%"]
        self._run(cmd)


# ============================================================================
# Sniffer Passivo Ethernet na Porta UDP 14560 (direto no switch br-tmr)
# ============================================================================

class EthernetWireSniffer:
    """Captura passivamente todos os broadcasts UDP (14560) que passam pelo switch br-tmr."""

    def __init__(self) -> None:
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self.t0 = time.monotonic()
        self.packets: List[WirePacket] = []
        self.latest_score: Dict[int, WirePacket] = {}
        self.latest_lpi: Dict[int, WirePacket] = {}
        self.ui_history: Dict[int, deque] = {0: deque(maxlen=420), 1: deque(maxlen=420), 2: deque(maxlen=420)}
        self._last_hist_t: Dict[int, float] = {0: -1.0, 1: -1.0, 2: -1.0}
        self._recent_ts: Dict[int, deque] = {0: deque(maxlen=120), 1: deque(maxlen=120), 2: deque(maxlen=120)}
        self._sock: Optional[socket.socket] = None

    def start(self) -> None:
        self.t0 = time.monotonic()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        # Vincula à interface do switch br-tmr para receber apenas tráfego do barramento virtual
        try:
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, b"br-tmr\0")
        except OSError:
            pass
        self._sock.bind(("", UDP_PORT))
        self._sock.settimeout(0.1)
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="wire_sniffer", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def now_s(self) -> float:
        return time.monotonic() - self.t0

    def _run(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            try:
                raw, addr = self._sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break

            t_s = time.monotonic() - self.t0
            if len(raw) < ETH_HDR_SIZE:
                continue

            sender_id, counter, _ts_us, msg_type, payload = struct.unpack_from(ETH_HDR_FMT, raw, 0)
            pkt = WirePacket(
                t_s=t_s,
                src_ip=addr[0],
                sender_id=sender_id,
                counter=counter,
                msg_type=msg_type,
            )

            if msg_type == ETH_MSG_EKF_SCORE:
                (
                    _inst_id,
                    _ts_utc,
                    _vel_test,
                    pos_test,
                    hgt_test,
                    hdg_test,
                    pos_var,
                    vel_var,
                    ekf_flags,
                    _nav_state,
                    leader_id,
                    voted_id,
                    leader_epoch,
                    filt_score,
                ) = struct.unpack_from(EKF_SCORE_FMT, payload, 0)
                pkt.pos_test = pos_test
                pkt.hgt_test = hgt_test
                pkt.hdg_test = hdg_test
                pkt.ekf_flags = ekf_flags
                pkt.raw_score = compute_raw_score(pos_test, hgt_test, hdg_test, pos_var, vel_var)
                pkt.filtered_score = filt_score
                pkt.confirmed_leader = leader_id
                pkt.voted_leader = voted_id
                pkt.leader_epoch = leader_epoch
            elif msg_type == ETH_MSG_LEADER_INFO:
                fields = struct.unpack_from(LPI_FMT, payload, 0)
                pkt.lpi_pos = (fields[3], fields[4], fields[5])
                pkt.lpi_q = (fields[6], fields[7], fields[8], fields[9])
            else:
                pkt.text = payload.split(b"\x00", 1)[0].decode("utf-8", errors="replace")

            with self._lock:
                self.packets.append(pkt)
                if msg_type == ETH_MSG_EKF_SCORE:
                    self.latest_score[sender_id] = pkt
                    if sender_id in self._recent_ts:
                        self._recent_ts[sender_id].append(t_s)
                        if (t_s - self._last_hist_t[sender_id]) >= 0.05:
                            self.ui_history[sender_id].append(
                                (round(t_s, 3), round(pkt.filtered_score, 4), pkt.confirmed_leader)
                            )
                            self._last_hist_t[sender_id] = t_s
                elif msg_type == ETH_MSG_LEADER_INFO:
                    self.latest_lpi[sender_id] = pkt

    def snapshot_latest(self) -> Tuple[Dict[int, WirePacket], Dict[int, WirePacket]]:
        with self._lock:
            return dict(self.latest_score), dict(self.latest_lpi)

    def current_consensus_leader(self, max_age_s: float = 0.5) -> int:
        now = self.now_s()
        latest, _ = self.snapshot_latest()
        votes: Dict[int, int] = {}
        for nid, pkt in latest.items():
            if (now - pkt.t_s) <= max_age_s and pkt.confirmed_leader >= 0:
                votes[pkt.confirmed_leader] = votes.get(pkt.confirmed_leader, 0) + 1
        if not votes:
            return -1
        return max(votes.items(), key=lambda kv: (kv[1], -kv[0]))[0]


# ============================================================================
# Gerenciador de 1 Instância Real PX4 SITL dentro de seu Network Namespace
# ============================================================================

class SimulatedPixhawk:
    def __init__(self, node_id: int, px4_bin: Path, etc_dir: Path, run_dir: Path) -> None:
        self.node_id = node_id
        self.px4_bin = px4_bin
        self.etc_dir = etc_dir
        self.work_dir = run_dir / f"px4_{node_id}"
        self.log_path = run_dir / f"px4_{node_id}.log"
        self.proc: Optional[subprocess.Popen] = None
        self._reader: Optional[threading.Thread] = None
        self._lines: deque[str] = deque(maxlen=400)
        self._lock = threading.Lock()
        self._log_fp = None
        self.alive = False

    def start(self, autostart: int = 10040) -> None:
        self.work_dir.mkdir(parents=True, exist_ok=True)
        # Limpa sockets/locks e parâmetros antigos desta instância para garantir boot limpo
        for p in (Path(f"/tmp/px4-sock-{self.node_id}"), Path(f"/tmp/px4_lock-{self.node_id}")):
            p.unlink(missing_ok=True)
        for fname in ("parameters.bson", "parameters_backup.bson"):
            p = self.work_dir / fname
            if p.exists():
                p.unlink()

        env = os.environ.copy()
        env["PX4_SYS_AUTOSTART"] = str(autostart)
        env["PX4_SIM_MODEL"] = "quadx"
        env["PX4_PARAM_SYS_PX4_COMM_ID"] = str(self.node_id)
        env["PX4_PARAM_SYS_FAILURE_EN"] = "1"
        env["PX4_PARAM_EKF2_EV_CTRL"] = "15"
        env["PX4_PARAM_EKF2_EVP_NOISE"] = "0.01"
        env["PX4_PARAM_SDLOG_MODE"] = "1"       # grava .ulg desde o boot
        env["PX4_PARAM_SDLOG_PROFILE"] = "1"
        # Permite armar e decolar autonomamente em SITL sem rádio RC físico
        env["PX4_PARAM_COM_RCL_EXCEPT"] = "7"
        env["PX4_PARAM_COM_RC_IN_MODE"] = "4"
        env["PX4_PARAM_NAV_DLL_ACT"] = "0"
        env["PX4_PARAM_MIS_TAKEOFF_ALT"] = "5.0"
        env["PX4_PARAM_COM_DISARM_PRFLT"] = "-1"
        env["PX4_PARAM_COM_DISARM_LAND"] = "2.0"
        # Em GD_sitl, PWMSim usa prefixo HIL_ACT (em vez de PWM_MAIN de px4_sitl)
        env["PX4_PARAM_HIL_ACT_FUNC1"] = "101"
        env["PX4_PARAM_HIL_ACT_FUNC2"] = "102"
        env["PX4_PARAM_HIL_ACT_FUNC3"] = "103"
        env["PX4_PARAM_HIL_ACT_FUNC4"] = "104"
        # Desabilita lockstep para que cada Pixhawk rode em tempo real independente (como hardware!)
        env["PX4_SIM_SPEED_FACTOR"] = "1"

        cmd = [
            "ip", "netns", "exec", f"px4_ns{self.node_id}",
            str(self.px4_bin),
            "-i", str(self.node_id),
            "-w", str(self.work_dir),
            str(self.etc_dir),
        ]

        self._log_fp = open(self.log_path, "a", encoding="utf-8", buffering=1)
        self._log_fp.write(f"\n=== START PX4 #{self.node_id} ({datetime.datetime.now().isoformat()}) ===\n")

        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            cwd=str(self.etc_dir.parent),
            env=env,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self.alive = True
        self._reader = threading.Thread(target=self._read_loop, name=f"px4_log_{self.node_id}", daemon=True)
        self._reader.start()

    def _read_loop(self) -> None:
        assert self.proc is not None and self.proc.stdout is not None
        for line in self.proc.stdout:
            clean = line.rstrip("\r\n")
            with self._lock:
                self._lines.append(clean)
            if self._log_fp:
                try:
                    self._log_fp.write(clean + "\n")
                except ValueError:
                    pass
        self.alive = False

    def wait_boot(self, timeout_s: float = 25.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.proc and self.proc.poll() is not None:
                return False
            with self._lock:
                joined = "\n".join(self._lines)
            if "Startup script returned successfully" in joined:
                return True
            time.sleep(0.15)
        return False

    def send_cmd(self, cmd: str) -> None:
        if self.proc and self.proc.stdin and self.proc.poll() is None:
            try:
                self.proc.stdin.write(cmd.strip() + "\n")
                self.proc.stdin.flush()
            except BrokenPipeError:
                pass

    def query_cmd(self, cmd: str, wait_s: float = 0.6) -> List[str]:
        with self._lock:
            before = len(self._lines)
            snapshot = list(self._lines)
        self.send_cmd(cmd)
        time.sleep(wait_s)
        with self._lock:
            after_lines = list(self._lines)
        if len(after_lines) >= before:
            return after_lines[max(0, len(after_lines) - (len(after_lines) - before) - 2):]
        # deque girou
        return after_lines[-20:]

    def kill_hard(self) -> None:
        """Simula perda súbita de energia (SIGKILL imediato)."""
        if self.proc and self.proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.proc.wait(timeout=3.0)
        self.alive = False
        for p in (Path(f"/tmp/px4-sock-{self.node_id}"), Path(f"/tmp/px4_lock-{self.node_id}")):
            p.unlink(missing_ok=True)
        print(f"[PX4 #{self.node_id}] HARD KILL (queda súbita de energia simulada)")

    def stop_graceful(self) -> None:
        if self.proc and self.proc.poll() is None:
            self.send_cmd("shutdown")
            try:
                self.proc.wait(timeout=4.0)
            except subprocess.TimeoutExpired:
                self.kill_hard()
        self.alive = False
        if self._log_fp:
            try:
                self._log_fp.close()
            except OSError:
                pass
            self._log_fp = None


# ============================================================================
# Análise Rigorosa da Captura Real de Rede (Ground Truth do Fio Ethernet)
# ============================================================================

@dataclass
class WindowAnalysis:
    duration_s: float
    disagreement_ms: float
    disagreement_pct: float
    split_brain_vote_ms: float      # >=2 nós com (confirmed==self && voted==self)
    split_brain_lpi_ms: float       # >=2 nós emitindo ETH_MSG_LEADER_INFO dentro de 50ms
    zero_leader_ms: float
    transition_ms: float            # duração da instabilidade após evento
    failover_latency_ms: float      # tempo até novo consenso estável após evento
    switches: int
    per_node_rate_hz: Dict[int, float]
    per_node_lpi_count: Dict[int, int]


def analyze_window(
    packets: List[WirePacket],
    t_start: float,
    t_end: float,
    expected_alive: Optional[List[int]] = None,
    event_t: Optional[float] = None,
    step_s: float = 0.002,
    node_timeout_s: float = 0.15,
) -> WindowAnalysis:
    """Reconstrói linha do tempo em 2ms a partir dos pacotes reais capturados no switch."""
    # Filtra pacotes até t_end (mantendo histórico imediatamente anterior a t_start para estado inicial)
    score_pkts = [p for p in packets if p.msg_type == ETH_MSG_EKF_SCORE and p.t_s <= t_end]
    lpi_pkts = [p for p in packets if p.msg_type == ETH_MSG_LEADER_INFO and t_start <= p.t_s <= t_end]

    per_node_counts = {0: 0, 1: 0, 2: 0}
    per_node_lpi = {0: 0, 1: 0, 2: 0}
    for p in score_pkts:
        if t_start <= p.t_s <= t_end and p.sender_id in per_node_counts:
            per_node_counts[p.sender_id] += 1
    for p in lpi_pkts:
        if p.sender_id in per_node_lpi:
            per_node_lpi[p.sender_id] += 1

    dur = max(1e-6, t_end - t_start)
    rates = {nid: per_node_counts[nid] / dur for nid in (0, 1, 2)}

    # Split-brain físico real de LPI: 2 emissores intercalados (A ... B ... A) dentro de 120ms,
    # e não uma passagem sequencial limpa (A, A, A, B, B, B).
    lpi_overlap_intervals: List[Tuple[float, float]] = []
    last_seen_lpi: Dict[int, float] = {}
    prev_lpi_sender: Optional[int] = None
    prev_lpi_time: float = -1.0
    for p in lpi_pkts:
        if p.sender_id not in (0, 1, 2):
            continue
        if prev_lpi_sender is not None and p.sender_id != prev_lpi_sender:
            # Verifica se o emissor atual já havia enviado antes do outro (intercalação A->B->A)
            if p.sender_id in last_seen_lpi and (p.t_s - prev_lpi_time) <= 0.120:
                if last_seen_lpi[p.sender_id] < prev_lpi_time and (p.t_s - last_seen_lpi[p.sender_id]) <= 0.200:
                    lpi_overlap_intervals.append((prev_lpi_time, p.t_s))
        last_seen_lpi[p.sender_id] = p.t_s
        prev_lpi_sender = p.sender_id
        prev_lpi_time = p.t_s

    # Soma intervalos sobrepostos de split-brain LPI (ms)
    lpi_overlap_intervals.sort()
    sb_lpi_s = 0.0
    if lpi_overlap_intervals:
        cur_s, cur_e = lpi_overlap_intervals[0]
        for s_i, e_i in lpi_overlap_intervals[1:]:
            if s_i <= cur_e:
                cur_e = max(cur_e, e_i)
            else:
                sb_lpi_s += (cur_e - cur_s)
                cur_s, cur_e = s_i, e_i
        sb_lpi_s += (cur_e - cur_s)
    # Replay em grade uniforme step_s (2 ms)
    idx_s = 0
    last_score: Dict[int, WirePacket] = {}

    total_ticks = 0
    disagree_ticks = 0
    sb_vote_ticks = 0
    zero_ticks = 0

    prev_conf = {0: -1, 1: -1, 2: -1}
    switches = 0

    post_event: List[Tuple[float, Tuple[int, ...], bool]] = []

    t = t_start
    while t <= t_end:
        while idx_s < len(score_pkts) and score_pkts[idx_s].t_s <= t:
            p = score_pkts[idx_s]
            if p.sender_id in (0, 1, 2):
                if t >= t_start and prev_conf[p.sender_id] >= 0 and p.confirmed_leader != prev_conf[p.sender_id]:
                    switches += 1
                prev_conf[p.sender_id] = p.confirmed_leader
                last_score[p.sender_id] = p
            idx_s += 1

        # Quais nós estão realmente transmitindo neste instante
        if expected_alive is not None:
            active_ids = [nid for nid in expected_alive if nid in last_score and (t - last_score[nid].t_s) <= node_timeout_s]
        else:
            active_ids = [nid for nid in (0, 1, 2) if nid in last_score and (t - last_score[nid].t_s) <= node_timeout_s]

        if active_ids:
            total_ticks += 1
            confs = tuple(last_score[nid].confirmed_leader for nid in active_ids)
            disagree = (len(set(confs)) > 1) or (-1 in confs)
            if disagree:
                disagree_ticks += 1

            actuators = [
                nid for nid in active_ids
                if last_score[nid].confirmed_leader == nid and last_score[nid].voted_leader == nid
            ]
            if len(actuators) >= 2:
                sb_vote_ticks += 1
            if len(actuators) == 0:
                zero_ticks += 1

            if event_t is not None and t >= event_t:
                post_event.append((t, confs, disagree))

        t += step_s

    # Mede transição pós-evento e latência de failover
    transition_ms = 0.0
    failover_latency_ms = 0.0
    if event_t is not None and post_event:
        init_confs = post_event[0][1]
        final_confs = post_event[-1][1]
        final_ok = len(set(final_confs)) == 1 and final_confs[0] >= 0

        first_change: Optional[float] = None
        last_unstable: Optional[float] = None
        for ts, cf, dis in post_event:
            if first_change is None and (dis or cf != init_confs):
                first_change = ts
            if dis or (final_ok and cf != final_confs):
                last_unstable = ts

        if first_change is not None and last_unstable is not None and last_unstable >= first_change:
            transition_ms = (last_unstable - first_change) * 1000.0
        if last_unstable is not None:
            failover_latency_ms = (last_unstable - event_t) * 1000.0

    step_ms = step_s * 1000.0
    return WindowAnalysis(
        duration_s=dur,
        disagreement_ms=disagree_ticks * step_ms,
        disagreement_pct=(100.0 * disagree_ticks / total_ticks) if total_ticks else 0.0,
        split_brain_vote_ms=sb_vote_ticks * step_ms,
        split_brain_lpi_ms=sb_lpi_s * 1000.0,
        zero_leader_ms=zero_ticks * step_ms,
        transition_ms=transition_ms,
        failover_latency_ms=failover_latency_ms,
        switches=switches,
        per_node_rate_hz=rates,
        per_node_lpi_count=per_node_lpi,
    )


# ============================================================================
# Relatório HTML/SVG Autocontido + CSV
# ============================================================================

def save_wire_csv(path: Path, packets: List[WirePacket]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "t_s", "src_ip", "sender_id", "counter", "msg_type",
            "raw_score", "filtered_score", "confirmed_leader", "voted_leader",
            "leader_epoch", "ekf_flags", "pos_test", "hgt_test", "hdg_test",
            "lpi_x", "lpi_y", "lpi_z",
        ])
        for p in packets:
            w.writerow([
                f"{p.t_s:.6f}", p.src_ip, p.sender_id, p.counter, p.msg_type,
                f"{p.raw_score:.5f}" if math.isfinite(p.raw_score) else "",
                f"{p.filtered_score:.5f}" if math.isfinite(p.filtered_score) else "",
                p.confirmed_leader, p.voted_leader, p.leader_epoch, p.ekf_flags,
                f"{p.pos_test:.4f}" if math.isfinite(p.pos_test) else "",
                f"{p.hgt_test:.4f}" if math.isfinite(p.hgt_test) else "",
                f"{p.hdg_test:.4f}" if math.isfinite(p.hdg_test) else "",
                f"{p.lpi_pos[0]:.3f}" if math.isfinite(p.lpi_pos[0]) else "",
                f"{p.lpi_pos[1]:.3f}" if math.isfinite(p.lpi_pos[1]) else "",
                f"{p.lpi_pos[2]:.3f}" if math.isfinite(p.lpi_pos[2]) else "",
            ])


def save_html_report(
    path: Path,
    packets: List[WirePacket],
    events: List[BenchEvent],
    verdicts: List[TestVerdict],
    overall: WindowAnalysis,
) -> None:
    colors = ["#d62728", "#2ca02c", "#7b1fa2"]
    score_pkts = [p for p in packets if p.msg_type == ETH_MSG_EKF_SCORE]
    lpi_pkts = [p for p in packets if p.msg_type == ETH_MSG_LEADER_INFO]
    t_max = max((p.t_s for p in packets), default=1.0)
    t_min = min((p.t_s for p in score_pkts), default=0.0)
    span = max(0.5, t_max - t_min)

    w, h = 1120, 190
    ml, mr, mt, mb = 60, 20, 24, 28
    pw, ph = w - ml - mr, h - mt - mb

    def sx(t: float) -> float:
        return ml + ((t - t_min) / span) * pw

    def event_lines(svg: List[str], show_labels: bool = False) -> None:
        ev_colors = {"fault": "#c62828", "recovery": "#2e7d32", "phase": "#1565c0", "info": "#555"}
        for idx, ev in enumerate(events):
            if ev.t_s < t_min or ev.t_s > t_max:
                continue
            x = sx(ev.t_s)
            c = ev_colors.get(ev.kind, "#555")
            svg.append(f"<line x1='{x:.1f}' y1='{mt}' x2='{x:.1f}' y2='{mt+ph}' stroke='{c}' stroke-dasharray='4,3' stroke-width='1.1' opacity='0.8'/>")
            if show_labels:
                y_off = mt + 11 + (idx % 3) * 11
                svg.append(f"<text x='{x+3:.1f}' y='{y_off}' font-size='9' fill='{c}'>{ev.label}</text>")

    # Painel 1: EKF Filtered Score por Pixhawk
    vals = [p.filtered_score for p in score_pkts if math.isfinite(p.filtered_score)]
    y_max = max(vals) * 1.15 if vals else 1.0
    y_max = max(0.5, min(y_max, 5.0))

    def sy_score(v: float) -> float:
        clamped = max(0.0, min(v, y_max))
        return mt + ph - (clamped / y_max) * ph

    svg1 = [
        f"<svg viewBox='0 0 {w} {h}'>",
        f"<rect x='{ml}' y='{mt}' width='{pw}' height='{ph}' fill='#fcfcfc' stroke='#ddd'/>",
        f"<text x='{ml}' y='15' font-size='12' font-weight='bold'>1. EKF Filtered Score (capturado ao vivo no switch br-tmr)</text>",
    ]
    event_lines(svg1, show_labels=True)
    for nid in (0, 1, 2):
        pts = [
            f"{sx(p.t_s):.1f},{sy_score(p.filtered_score):.1f}"
            for p in score_pkts
            if p.sender_id == nid and math.isfinite(p.filtered_score)
        ]
        if pts:
            svg1.append(f"<polyline fill='none' stroke='{colors[nid]}' stroke-width='1.6' points='{' '.join(pts)}'/>")
    svg1.append(f"<text x='{ml-6}' y='{mt+10}' font-size='10' text-anchor='end'>{y_max:.2f}</text>")
    svg1.append(f"<text x='{ml-6}' y='{mt+ph}' font-size='10' text-anchor='end'>0.00</text>")
    svg1.append("</svg>")

    # Painel 2: Líder Confirmado por cada Pixhawk
    def sy_id(v: float) -> float:
        return mt + ph - ((v + 1.25) / 3.75) * ph

    svg2 = [
        f"<svg viewBox='0 0 {w} {h}'>",
        f"<rect x='{ml}' y='{mt}' width='{pw}' height='{ph}' fill='#fcfcfc' stroke='#ddd'/>",
        f"<text x='{ml}' y='15' font-size='12' font-weight='bold'>2. Líder Confirmado (quórum 2-de-3) reportado por cada Pixhawk</text>",
    ]
    for yv in (-1, 0, 1, 2):
        yy = sy_id(yv)
        svg2.append(f"<line x1='{ml}' y1='{yy:.1f}' x2='{ml+pw}' y2='{yy:.1f}' stroke='#eee'/>")
        svg2.append(f"<text x='{ml-6}' y='{yy+3:.1f}' font-size='10' text-anchor='end'>{yv}</text>")
    event_lines(svg2, show_labels=False)
    for nid in (0, 1, 2):
        off = nid * 0.09
        pts = [
            f"{sx(p.t_s):.1f},{sy_id(p.confirmed_leader + off):.1f}"
            for p in score_pkts
            if p.sender_id == nid
        ]
        if pts:
            svg2.append(f"<polyline fill='none' stroke='{colors[nid]}' stroke-width='1.8' points='{' '.join(pts)}'/>")
    svg2.append("</svg>")

    # Painel 3: Emissor real de ETH_MSG_LEADER_INFO (odometria do líder no fio)
    svg3 = [
        f"<svg viewBox='0 0 {w} {h}'>",
        f"<rect x='{ml}' y='{mt}' width='{pw}' height='{ph}' fill='#fcfcfc' stroke='#ddd'/>",
        f"<text x='{ml}' y='15' font-size='12' font-weight='bold'>3. Pacotes ETH_MSG_LEADER_INFO no fio (prova física de qual Pixhawk está liderando)</text>",
    ]
    for yv in (0, 1, 2):
        yy = sy_id(yv)
        svg3.append(f"<line x1='{ml}' y1='{yy:.1f}' x2='{ml+pw}' y2='{yy:.1f}' stroke='#eee'/>")
        svg3.append(f"<text x='{ml-6}' y='{yy+3:.1f}' font-size='10' text-anchor='end'>PX4 {yv}</text>")
    event_lines(svg3, show_labels=False)
    step_lpi = max(1, len(lpi_pkts) // 1500)
    for p in lpi_pkts[::step_lpi]:
        if p.sender_id in (0, 1, 2):
            cx = sx(p.t_s)
            cy = sy_id(p.sender_id)
            svg3.append(f"<circle cx='{cx:.1f}' cy='{cy:.1f}' r='2.2' fill='{colors[p.sender_id]}' opacity='0.8'/>")
    svg3.append(f"<text x='{ml+pw}' y='{h-6}' font-size='10' text-anchor='end'>{t_max:.1f} s</text>")
    svg3.append("</svg>")

    # Tabela de veredictos
    rows_html = []
    for v in verdicts:
        badge = "<span class='pass'>PASS</span>" if v.passed else "<span class='fail'>FAIL</span>"
        rows_html.append(f"<tr><td><b>{v.name}</b></td><td>{badge}</td><td>{v.summary}</td></tr>")

    html = f"""<!DOCTYPE html>
<html><head><meta charset='utf-8'>
<title>GD350 — Relatório 3× Pixhawk Ethernet SITL</title>
<style>
body{{font-family:Segoe UI,Arial,sans-serif;margin:24px;background:#f7f8fa;color:#1f2937}}
h1{{margin:0 0 6px}} .sub{{color:#555;margin-bottom:18px}}
.card{{background:#fff;border:1px solid #e2e8f0;border-radius:8px;padding:16px;margin:14px 0}}
table{{width:100%;border-collapse:collapse;font-size:13px}}
th,td{{text-align:left;padding:8px 10px;border-bottom:1px solid #eee}}
th{{background:#f1f5f9}}
.pass{{background:#dcfce7;color:#166534;padding:2px 8px;border-radius:4px;font-weight:bold}}
.fail{{background:#fee2e2;color:#991b1b;padding:2px 8px;border-radius:4px;font-weight:bold}}
svg{{width:100%;height:auto;display:block;margin:8px 0}}
.legend{{font-size:12px;color:#555}}
</style></head><body>
<h1>GD350 — Simulação Real 3× Pixhawk em Ethernet Virtual</h1>
<div class='sub'>
  Captura real no switch <code>br-tmr</code> (UDP 14560) |
  Total pacotes: <b>{len(packets)}</b> ({len(score_pkts)} EKF_SCORE, {len(lpi_pkts)} LEADER_INFO) |
  Discordância global: <b>{overall.disagreement_ms:.1f} ms ({overall.disagreement_pct:.2f}%)</b> |
  Split-Brain (voto): <b>{overall.split_brain_vote_ms:.1f} ms</b> |
  Split-Brain (LPI no fio): <b>{overall.split_brain_lpi_ms:.1f} ms</b>
</div>

<div class='card'>
  <h3>Veredictos dos Testes</h3>
  <table>
    <tr><th>Teste</th><th>Status</th><th>Detalhes</th></tr>
    {"".join(rows_html) if rows_html else "<tr><td colspan='3'>Sessão interativa</td></tr>"}
  </table>
</div>

<div class='card'>
  {"".join(svg1)}
  {"".join(svg2)}
  {"".join(svg3)}
  <div class='legend'>
    Cores: <b style='color:#d62728'>PX4 #0 (192.168.0.10)</b> |
    <b style='color:#2ca02c'>PX4 #1 (192.168.0.11)</b> |
    <b style='color:#7b1fa2'>PX4 #2 (192.168.0.12)</b>
  </div>
</div>
</body></html>"""

    path.write_text(html, encoding="utf-8")


# ============================================================================
# Orquestrador da Bancada 3× Pixhawk
# ============================================================================

class TmrHardwareBench:
    def __init__(
        self,
        px4_bin: Path,
        etc_dir: Path,
        run_dir: Path,
        delay_ms: float = 1.0,
        jitter_ms: float = 0.5,
        loss_pct: float = 0.0,
    ) -> None:
        self.px4_bin = px4_bin
        self.etc_dir = etc_dir
        self.run_dir = run_dir
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.net = VirtualEthernetSwitch(delay_ms=delay_ms, jitter_ms=jitter_ms, loss_pct=loss_pct)
        self.sniffer = EthernetWireSniffer()
        self.nodes: Dict[int, SimulatedPixhawk] = {
            i: SimulatedPixhawk(i, px4_bin, etc_dir, run_dir) for i in range(3)
        }
        self.events: List[BenchEvent] = []
        self.verdicts: List[TestVerdict] = []
        self.sensor_fault: Dict[int, bool] = {0: False, 1: False, 2: False}
        self._rebooting: Dict[int, bool] = {0: False, 1: False, 2: False}
        self._action_lock = threading.Lock()
        self._ui_last_eval_t: Optional[float] = None
        self._ui_disagreement_ms: float = 0.0
        self._ui_split_brain_ms: float = 0.0
        self.current_test: str = "Inicialização"
        self.current_test_desc: str = "Preparando 3× PX4 SITL + EKF2..."
        self.current_test_step: str = "Iniciando cluster..."

    def mark(self, label: str, kind: str = "info") -> float:
        t = self.sniffer.now_s()
        self.events.append(BenchEvent(t_s=t, label=label, kind=kind))
        self.current_test_step = label
        print(f"[t={t:6.2f}s] {label}")
        return t

    def start_cluster(self, stagger_ms: float = 150.0) -> None:
        # Encerra eventuais processos px4 SITL órfãos de sessões anteriores interrompidas
        subprocess.run(["pkill", "-9", "-f", str(self.px4_bin)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(0.2)
        # Remove sockets/locks residuais de sessões anteriores
        for p in Path("/tmp").glob("px4-sock-*"):
            p.unlink(missing_ok=True)
        for p in Path("/tmp").glob("px4_lock-*"):
            p.unlink(missing_ok=True)
        self.net.setup()
        self.sniffer.start()
        print("[BENCH] Iniciando 3 instâncias REAIS do PX4 (sihsim_quadx + EKF2 + ControlAllocator)...")
        for i in range(3):
            self.nodes[i].start()
            if stagger_ms > 0 and i < 2:
                time.sleep(stagger_ms / 1000.0)

        for i in range(3):
            ok = self.nodes[i].wait_boot(timeout_s=30.0)
            if not ok:
                raise RuntimeError(f"PX4 #{i} falhou ao inicializar. Veja {self.nodes[i].log_path}")
            print(f"[BENCH] PX4 #{i} inicializado (192.168.0.{10 + i})")

        # Aguarda EKF2 convergir no solo antes de iniciar o consenso
        print("[BENCH] Aguardando EKF2 estabilizar nas 3 Pixhawks (3s)...")
        time.sleep(3.0)

        # Inicia sensor_can_publisher nas 3 Pixhawks com pequena defasagem real
        self.mark("start sensor_can_publisher", "phase")
        for i in range(3):
            self.nodes[i].send_cmd("sensor_can_publisher start -1")
            time.sleep(0.03)

        # Aguarda tráfego UDP aparecer dos 3 nós
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            latest, _ = self.sniffer.snapshot_latest()
            if len(latest) == 3:
                break
            time.sleep(0.1)

        latest, _ = self.sniffer.snapshot_latest()
        if len(latest) < 3:
            raise RuntimeError(f"Apenas {len(latest)}/3 Pixhawks transmitindo na porta UDP 14560! Veja logs em {self.run_dir}")
        print("[BENCH] Todas as 3 Pixhawks comunicando via Ethernet UDP 14560!")
        time.sleep(1.0)

    def stop_cluster(self) -> None:
        print("[BENCH] Encerrando 3 Pixhawks e desmontando switch virtual...")
        for i in range(3):
            self.nodes[i].stop_graceful()
        self.sniffer.stop()
        self.net.teardown()
        for p in Path("/tmp").glob("px4-sock-*"):
            p.unlink(missing_ok=True)
        for p in Path("/tmp").glob("px4_lock-*"):
            p.unlink(missing_ok=True)

    def verify_actuators_single_leader(self, expected_leader: int) -> Tuple[bool, str]:
        """Verifica diretamente via `listener actuator_motors -n 1` se apenas o líder atua."""
        # Nota: no SIH desarmado, ControlAllocator ainda publica actuator_motors (com NaN/disarmed)
        # apenas quando leader_id == _my_id! Verificamos via sensor_can_publisher status.
        actuating_nodes = []
        for i in range(3):
            if not self.nodes[i].alive:
                continue
            out = self.nodes[i].query_cmd("sensor_can_publisher status", wait_s=0.4)
            text = "\n".join(out)
            if "actuate=YES" in text:
                actuating_nodes.append(i)
        ok = (actuating_nodes == [expected_leader])
        return ok, f"actuate=YES em {actuating_nodes} (esperado [{expected_leader}])"

    # ------------------------------------------------------------------
    # Testes Automatizados
    # ------------------------------------------------------------------

    def test_steady(self, duration_s: float = 5.0) -> TestVerdict:
        t0 = self.mark("TEST: steady-state (5s)", "phase")
        time.sleep(duration_s)
        t1 = self.sniffer.now_s()

        ana = analyze_window(self.sniffer.packets, t0, t1, expected_alive=[0, 1, 2])
        leader = self.sniffer.current_consensus_leader()
        act_ok, act_msg = self.verify_actuators_single_leader(leader)

        passed = (
            leader in (0, 1, 2)
            and ana.disagreement_pct < 2.0
            and ana.split_brain_vote_ms <= 25.0
            and ana.split_brain_lpi_ms <= 25.0
            and act_ok
            and all(r >= 30.0 for r in ana.per_node_rate_hz.values())
        )
        summary = (
            f"líder={leader} | discord={ana.disagreement_ms:.1f}ms ({ana.disagreement_pct:.2f}%) | "
            f"split-brain(voto/LPI)={ana.split_brain_vote_ms:.1f}/{ana.split_brain_lpi_ms:.1f}ms | "
            f"taxas={[round(ana.per_node_rate_hz[i], 1) for i in range(3)]}Hz | {act_msg}"
        )
        v = TestVerdict("steady", passed, summary, {"disagreement_ms": ana.disagreement_ms, "split_brain_ms": ana.split_brain_vote_ms})
        self.verdicts.append(v)
        return v

    def test_cable_cut(self) -> TestVerdict:
        leader = self.sniffer.current_consensus_leader()
        if leader < 0:
            leader = 0
        survivors = [i for i in range(3) if i != leader]

        t_ev = self.mark(f"FAULT: cut cable PX4 #{leader}", "fault")
        self.net.cut_cable(leader)
        time.sleep(2.5)
        t_mid = self.sniffer.now_s()

        ana_cut = analyze_window(
            self.sniffer.packets, t_ev, t_mid, expected_alive=survivors, event_t=t_ev
        )
        new_leader = self.sniffer.current_consensus_leader()

        # Reconecta o cabo e verifica retorno limpo sem split-brain
        t_rec = self.mark(f"RECOVERY: replug PX4 #{leader}", "recovery")
        self.net.replug_cable(leader)
        time.sleep(2.5)
        t_end = self.sniffer.now_s()

        ana_rec = analyze_window(
            self.sniffer.packets, t_rec, t_end, expected_alive=[0, 1, 2], event_t=t_rec
        )

        passed = (
            new_leader in survivors
            and ana_cut.failover_latency_ms <= 250.0
            and ana_cut.transition_ms <= 100.0
            and ana_cut.split_brain_vote_ms <= 30.0
            and ana_rec.split_brain_vote_ms <= 40.0
            and ana_rec.disagreement_pct < 5.0
        )
        summary = (
            f"líder {leader}→{new_leader} | failover={ana_cut.failover_latency_ms:.1f}ms | "
            f"transição={ana_cut.transition_ms:.1f}ms | split-brain(cut/replug)="
            f"{ana_cut.split_brain_vote_ms:.1f}/{ana_rec.split_brain_vote_ms:.1f}ms | "
            f"discord_replug={ana_rec.disagreement_ms:.1f}ms"
        )
        v = TestVerdict("cable_cut", passed, summary, {"failover_ms": ana_cut.failover_latency_ms, "transition_ms": ana_cut.transition_ms})
        self.verdicts.append(v)
        return v

    def test_kill_leader(self) -> TestVerdict:
        leader = self.sniffer.current_consensus_leader()
        if leader < 0:
            leader = 0
        survivors = [i for i in range(3) if i != leader]

        t_ev = self.mark(f"FAULT: SIGKILL PX4 #{leader}", "fault")
        self.nodes[leader].kill_hard()
        time.sleep(2.5)
        t_mid = self.sniffer.now_s()

        ana_kill = analyze_window(
            self.sniffer.packets, t_ev, t_mid, expected_alive=survivors, event_t=t_ev
        )
        new_leader = self.sniffer.current_consensus_leader()

        # Reinicia a Pixhawk morta e verifica reintegração
        self.mark(f"RECOVERY: reboot PX4 #{leader}", "recovery")
        self._rebooting[leader] = True
        try:
            self.nodes[leader].start()
            boot_ok = self.nodes[leader].wait_boot(timeout_s=25.0)
            if boot_ok:
                time.sleep(2.0)
                self.nodes[leader].send_cmd("sensor_can_publisher start -1")
        finally:
            self._rebooting[leader] = False
        if boot_ok:
            t_rejoin = self.sniffer.now_s()
            time.sleep(2.5)
            t_end = self.sniffer.now_s()
            ana_rec = analyze_window(self.sniffer.packets, t_rejoin, t_end, expected_alive=[0, 1, 2])
        else:
            ana_rec = analyze_window(self.sniffer.packets, t_mid, self.sniffer.now_s(), expected_alive=survivors)

        passed = (
            boot_ok
            and new_leader in survivors
            and ana_kill.failover_latency_ms <= 250.0
            and ana_kill.transition_ms <= 100.0
            and ana_kill.split_brain_vote_ms <= 30.0
            and ana_rec.split_brain_vote_ms <= 40.0
        )
        summary = (
            f"líder {leader}→{new_leader} | failover={ana_kill.failover_latency_ms:.1f}ms | "
            f"transição={ana_kill.transition_ms:.1f}ms | split-brain={ana_kill.split_brain_vote_ms:.1f}ms | "
            f"reboot={'OK' if boot_ok else 'FAIL'} (discord_rejoin={ana_rec.disagreement_ms:.1f}ms)"
        )
        v = TestVerdict("kill_leader", passed, summary, {"failover_ms": ana_kill.failover_latency_ms, "transition_ms": ana_kill.transition_ms})
        self.verdicts.append(v)
        return v

    def test_gps_fault(self) -> TestVerdict:
        leader = self.sniffer.current_consensus_leader()
        if leader < 0:
            leader = 0

        # Injeta falha real nos módulos SIH (sensor_gps_sim stop + offset de 300 Pa no barômetro)
        t_ev = self.mark(f"FAULT: GPS stop + BARO +300Pa on PX4 #{leader}", "fault")
        self.nodes[leader].send_cmd("sensor_gps_sim stop")
        self.nodes[leader].send_cmd("param set SIM_BARO_OFF_P 300")
        self.sensor_fault[leader] = True
        time.sleep(5.0)
        t_mid = self.sniffer.now_s()

        ana_fault = analyze_window(
            self.sniffer.packets, t_ev, t_mid, expected_alive=[0, 1, 2], event_t=t_ev
        )
        new_leader = self.sniffer.current_consensus_leader()

        # Restaura sensores
        self.mark(f"RECOVERY: GPS start + BARO 0Pa on PX4 #{leader}", "recovery")
        self.nodes[leader].send_cmd("param set SIM_BARO_OFF_P 0")
        self.nodes[leader].send_cmd("sensor_gps_sim start")
        self.sensor_fault[leader] = False
        time.sleep(2.5)

        passed = (
            new_leader in (0, 1, 2)
            and new_leader != leader
            and ana_fault.split_brain_vote_ms <= 40.0
            and ana_fault.split_brain_lpi_ms <= 60.0
            and ana_fault.disagreement_pct < 5.0
        )
        switched_str = f"trocou {leader}→{new_leader}" if new_leader != leader else f"NÃO trocou (manteve {leader})"
        summary = (
            f"{switched_str} | transição={ana_fault.transition_ms:.1f}ms | "
            f"discord={ana_fault.disagreement_ms:.1f}ms ({ana_fault.disagreement_pct:.2f}%) | "
            f"split-brain(voto/LPI)={ana_fault.split_brain_vote_ms:.1f}/{ana_fault.split_brain_lpi_ms:.1f}ms"
        )
        v = TestVerdict("gps_fault", passed, summary, {"disagreement_ms": ana_fault.disagreement_ms, "split_brain_ms": ana_fault.split_brain_vote_ms})
        self.verdicts.append(v)
        return v

    def test_net_stress(self) -> TestVerdict:
        t0 = self.mark("FAULT: tc netem 8ms±4ms loss 5% (todos)", "fault")
        for i in range(3):
            self.net.set_netem(i, 8.0, 4.0, 5.0)
        time.sleep(4.0)

        leader = self.sniffer.current_consensus_leader()
        if leader >= 0:
            self.mark(f"FAULT: tc netem loss 30% no líder #{leader}", "fault")
            self.net.set_netem(leader, 15.0, 8.0, 30.0)
            time.sleep(3.0)
        t1 = self.sniffer.now_s()

        ana = analyze_window(self.sniffer.packets, t0, t1, expected_alive=[0, 1, 2])

        self.mark("RECOVERY: netem normal", "recovery")
        for i in range(3):
            self.net.set_netem(i, self.net.delay_ms, self.net.jitter_ms, self.net.loss_pct)
        time.sleep(1.5)

        passed = (
            ana.split_brain_vote_ms <= 50.0
            and ana.disagreement_pct < 10.0
        )
        summary = (
            f"discord={ana.disagreement_ms:.1f}ms ({ana.disagreement_pct:.2f}%) | "
            f"split-brain(voto/LPI)={ana.split_brain_vote_ms:.1f}/{ana.split_brain_lpi_ms:.1f}ms | "
            f"trocas={ana.switches}"
        )
        v = TestVerdict("net_stress", passed, summary, {"disagreement_pct": ana.disagreement_pct, "split_brain_ms": ana.split_brain_vote_ms})
        self.verdicts.append(v)
        return v

    def test_double_fail(self) -> TestVerdict:
        l1 = self.sniffer.current_consensus_leader()
        if l1 < 0:
            l1 = 0
        self.mark(f"FAULT: cut #1 (PX4 #{l1})", "fault")
        self.net.cut_cable(l1)
        time.sleep(1.5)

        l2 = self.sniffer.current_consensus_leader()
        if l2 < 0 or l2 == l1:
            l2 = (l1 + 1) % 3
        survivor = [i for i in range(3) if i not in (l1, l2)][0]

        t_ev = self.mark(f"FAULT: cut #2 (PX4 #{l2}) -> só #{survivor} vivo", "fault")
        self.net.cut_cable(l2)
        time.sleep(2.0)
        t_mid = self.sniffer.now_s()

        ana_solo = analyze_window(
            self.sniffer.packets, t_ev, t_mid, expected_alive=[survivor], event_t=t_ev
        )
        solo_leader = self.sniffer.current_consensus_leader()

        # Restaura os 2 cabos
        t_rec = self.mark(f"RECOVERY: replug #{l1} e #{l2}", "recovery")
        self.net.replug_cable(l1)
        self.net.replug_cable(l2)
        time.sleep(2.5)
        t_end = self.sniffer.now_s()
        ana_rec = analyze_window(self.sniffer.packets, t_rec, t_end, expected_alive=[0, 1, 2])

        passed = (
            solo_leader == survivor
            and ana_solo.failover_latency_ms <= 250.0
            and ana_rec.disagreement_pct < 10.0
            and ana_rec.split_brain_vote_ms <= 60.0
        )
        summary = (
            f"3→2→1 sobrevivente=#{survivor} (eleito={solo_leader}) | "
            f"failover_solo={ana_solo.failover_latency_ms:.1f}ms | "
            f"retorno 1→3 discord={ana_rec.disagreement_ms:.1f}ms split-brain={ana_rec.split_brain_vote_ms:.1f}ms"
        )
        v = TestVerdict("double_fail", passed, summary, {"failover_ms": ana_solo.failover_latency_ms})
        self.verdicts.append(v)
        return v

    def arm_and_takeoff(self) -> None:
        self.mark("FLIGHT: arm + takeoff (5m) em todas as Pixhawks vivas", "phase")
        for i in range(3):
            if self.nodes[i].alive:
                self.nodes[i].send_cmd("commander arm -f")
        time.sleep(0.5)
        for i in range(3):
            if self.nodes[i].alive:
                self.nodes[i].send_cmd("commander takeoff")

    def command_land(self) -> None:
        self.mark("FLIGHT: commander land", "phase")
        for i in range(3):
            if self.nodes[i].alive:
                self.nodes[i].send_cmd("commander land")

    def query_local_pos(self, node_id: int) -> Optional[Tuple[float, float, float]]:
        if not self.nodes[node_id].alive:
            return None
        out = self.nodes[node_id].query_cmd("listener vehicle_local_position -n 1", wait_s=0.45)
        txt = "\n".join(out)
        mx = re.search(r"\bx:\s*(-?[0-9]+(?:\.[0-9]+)?)", txt)
        my = re.search(r"\by:\s*(-?[0-9]+(?:\.[0-9]+)?)", txt)
        mz = re.search(r"\bz:\s*(-?[0-9]+(?:\.[0-9]+)?)", txt)
        if mx and my and mz:
            return (float(mx.group(1)), float(my.group(1)), float(mz.group(1)))
        return None

    def current_altitude_m(self) -> float:
        leader = self.sniffer.current_consensus_leader(max_age_s=0.5)
        _, latest_lpi = self.sniffer.snapshot_latest()
        lp = latest_lpi.get(leader) if leader >= 0 else None
        if lp is None and latest_lpi:
            lp = max(latest_lpi.values(), key=lambda x: x.t_s)
        if lp is not None and math.isfinite(lp.lpi_pos[2]):
            return max(0.0, -lp.lpi_pos[2])
        return 0.0

    def test_inflight_failover(self) -> TestVerdict:
        """
        Teste dinâmico EM VOO:
          1. Arma e decola o GD350 (3 Pixhawks acopladas no mesmo corpo rígido SIH) até ~5m.
          2. Mede erro de convergência EKF2 (posição 3D) entre líder e servas durante o voo.
          3. Injeta falha GPS+Baro no líder EM VOO -> valida troca limpa sem queda.
          4. Injeta SIGKILL no líder atual EM VOO -> valida captura no ar pelo novo líder.
          5. Comanda pouso e reinicia a Pixhawk morta.
        """
        self.arm_and_takeoff()

        # Aguarda subir acima de 3.2m (até 14s)
        max_alt_climb = 0.0
        deadline = time.monotonic() + 14.0
        while time.monotonic() < deadline:
            alt = self.current_altitude_m()
            max_alt_climb = max(max_alt_climb, alt)
            if alt >= 3.5:
                time.sleep(1.5)
                break
            time.sleep(0.25)

        alt_hover = self.current_altitude_m()
        l_start = self.sniffer.current_consensus_leader()
        if l_start < 0:
            l_start = 0

        # Verifica convergência EKF2 das servas em relação à líder em voo
        pos_by_node: Dict[int, Tuple[float, float, float]] = {}
        for i in range(3):
            p = self.query_local_pos(i)
            if p is not None:
                pos_by_node[i] = p
        max_slave_err = 0.0
        if l_start in pos_by_node:
            lx, ly, lz = pos_by_node[l_start]
            for i, (px, py, pz) in pos_by_node.items():
                if i != l_start:
                    err = math.sqrt((px - lx) ** 2 + (py - ly) ** 2 + (pz - lz) ** 2)
                    max_slave_err = max(max_slave_err, err)

        act_ok_air, act_msg_air = self.verify_actuators_single_leader(l_start)

        # Falha #1 EM VOO: GPS+Baro no líder
        t_f1 = self.mark(f"IN-FLIGHT FAULT #1: GPS+BARO on leader #{l_start} (alt={alt_hover:.1f}m)", "fault")
        self.nodes[l_start].send_cmd("sensor_gps_sim stop")
        self.nodes[l_start].send_cmd("param set SIM_BARO_OFF_P 300")
        self.sensor_fault[l_start] = True
        min_alt_f1 = alt_hover
        for _ in range(18):
            time.sleep(0.25)
            min_alt_f1 = min(min_alt_f1, self.current_altitude_m())
        t_f1_end = self.sniffer.now_s()
        l_after_f1 = self.sniffer.current_consensus_leader()
        ana_f1 = analyze_window(self.sniffer.packets, t_f1, t_f1_end, expected_alive=[0, 1, 2], event_t=t_f1)

        # Restaura sensores da antiga líder
        self.nodes[l_start].send_cmd("param set SIM_BARO_OFF_P 0")
        self.nodes[l_start].send_cmd("sensor_gps_sim start")
        self.sensor_fault[l_start] = False
        time.sleep(1.0)

        # Falha #2 EM VOO: SIGKILL no líder atual no ar!
        l_kill = l_after_f1 if l_after_f1 in (0, 1, 2) else l_start
        survivors = [i for i in range(3) if i != l_kill]
        t_f2 = self.mark(f"IN-FLIGHT FAULT #2: SIGKILL leader #{l_kill} (alt={self.current_altitude_m():.1f}m)", "fault")
        self.nodes[l_kill].kill_hard()
        min_alt_f2 = self.current_altitude_m()
        for _ in range(16):
            time.sleep(0.2)
            min_alt_f2 = min(min_alt_f2, self.current_altitude_m())
        t_f2_end = self.sniffer.now_s()
        alt_after_kill = self.current_altitude_m()
        l_after_f2 = self.sniffer.current_consensus_leader()
        ana_f2 = analyze_window(self.sniffer.packets, t_f2, t_f2_end, expected_alive=survivors, event_t=t_f2)

        # Pouso + reboot da Pixhawk morta para deixar o cluster limpo
        self.command_land()
        time.sleep(4.5)
        self._rebooting[l_kill] = True
        try:
            self.nodes[l_kill].start()
            if self.nodes[l_kill].wait_boot(25.0):
                time.sleep(2.0)
                self.nodes[l_kill].send_cmd("sensor_can_publisher start -1")
        finally:
            self._rebooting[l_kill] = False

        passed = (
            max_alt_climb >= 3.2
            and act_ok_air
            and max_slave_err < 1.5
            and l_after_f1 != l_start
            and l_after_f2 in survivors
            and alt_after_kill >= 2.0
            and ana_f1.split_brain_vote_ms <= 40.0
            and ana_f2.split_brain_vote_ms <= 40.0
            and ana_f2.failover_latency_ms <= 260.0
        )
        summary = (
            f"alt_voo={alt_hover:.1f}m | err_serva={max_slave_err:.2f}m | {act_msg_air} | "
            f"GPS_fail {l_start}→{l_after_f1} (trans={ana_f1.transition_ms:.0f}ms, min_alt={min_alt_f1:.1f}m) | "
            f"KILL_ar {l_kill}→{l_after_f2} (failover={ana_f2.failover_latency_ms:.0f}ms, alt_pos={alt_after_kill:.1f}m, "
            f"sb={ana_f1.split_brain_vote_ms:.0f}/{ana_f2.split_brain_vote_ms:.0f}ms)"
        )
        v = TestVerdict(
            "inflight",
            passed,
            summary,
            {"alt_hover_m": alt_hover, "max_slave_err_m": max_slave_err, "kill_failover_ms": ana_f2.failover_latency_ms},
        )
        self.verdicts.append(v)
        return v

    # ------------------------------------------------------------------
    # Modo Interativo ao Vivo
    # ------------------------------------------------------------------

    def interactive_shell(self, shutdown_event: Optional[threading.Event] = None) -> None:
        import select
        print(
            "\n================ MODO INTERATIVO (3× PIXHAWK REAIS) ================\n"
            "Comandos disponíveis:\n"
            "  <id>: <cmd>             Envia comando NSH p/ PX4 0, 1 ou 2 (ex: 0: sensor_can_publisher status)\n"
            "  cut <id>                Desconecta cabo Ethernet da PX4 <id>\n"
            "  replug <id>             Reconecta cabo Ethernet da PX4 <id>\n"
            "  netem <id> <d> <j> <l>  Aplica tc netem (delay_ms jitter_ms loss_pct)\n"
            "  kill <id>               SIGKILL na PX4 <id> (queda de energia)\n"
            "  reboot <id>             Reinicia a PX4 <id>\n"
            "  fault <id> <sensor> <m> Ex: fault 0 gps off | fault 0 gps ok\n"
            "  takeoff / land          Arma e decola para 5m / pousa a aeronave compartilhada\n"
            "  live                    Mostra estado instantâneo no fio Ethernet\n"
            "  quit                    Encerra e salva relatório HTML + CSV + ULogs\n"
            "===================================================================="
        )
        sys.stdout.write("tmr-bench> ")
        sys.stdout.flush()
        while True:
            if shutdown_event and shutdown_event.is_set():
                print("\n[UI] Encerramento solicitado pela interface web.")
                break
            try:
                ready, _, _ = select.select([sys.stdin], [], [], 0.25)
                if not ready:
                    continue
                raw_line = sys.stdin.readline()
                if raw_line == "":
                    print()
                    break
                line = raw_line.strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                sys.stdout.write("tmr-bench> ")
                sys.stdout.flush()
                continue
            if line in ("quit", "exit", "q"):
                break
            if line == "live":
                latest, lpi = self.sniffer.snapshot_latest()
                now = self.sniffer.now_s()
                for nid in (0, 1, 2):
                    p = latest.get(nid)
                    lp = lpi.get(nid)
                    if p and (now - p.t_s) < 1.0:
                        lpi_age = f"{(now - lp.t_s)*1000:.0f}ms" if lp else "nunca"
                        print(
                            f"  PX4 #{nid} ({p.src_ip}) | age={(now-p.t_s)*1000:4.0f}ms | "
                            f"filt={p.filtered_score:.3f} raw={p.raw_score:.3f} | "
                            f"vote={p.voted_leader} conf={p.confirmed_leader} ep={p.leader_epoch} | "
                            f"LPI_last={lpi_age}"
                        )
                    else:
                        print(f"  PX4 #{nid} | OFFLINE / SEM PACOTES")
                sys.stdout.write("tmr-bench> ")
                sys.stdout.flush()
                continue

            m = re.match(r"^([012])\s*:\s*(.+)$", line)
            if m:
                nid = int(m.group(1))
                cmd = m.group(2)
                out = self.nodes[nid].query_cmd(cmd, wait_s=0.6)
                for ol in out:
                    print(f"  [PX4 #{nid}] {ol}")
                sys.stdout.write("tmr-bench> ")
                sys.stdout.flush()
                continue

            parts = line.split()
            op = parts[0]
            try:
                if op == "cut" and len(parts) == 2:
                    nid = int(parts[1])
                    self.mark(f"cut PX4 #{nid}", "fault")
                    self.net.cut_cable(nid)
                elif op == "replug" and len(parts) == 2:
                    nid = int(parts[1])
                    self.mark(f"replug PX4 #{nid}", "recovery")
                    self.net.replug_cable(nid)
                elif op == "netem" and len(parts) == 5:
                    nid = int(parts[1])
                    d, j, l = float(parts[2]), float(parts[3]), float(parts[4])
                    self.mark(f"netem #{nid} {d}ms±{j}ms {l}%", "fault")
                    self.net.set_netem(nid, d, j, l)
                elif op == "kill" and len(parts) == 2:
                    nid = int(parts[1])
                    self.mark(f"kill PX4 #{nid}", "fault")
                    self.nodes[nid].kill_hard()
                elif op == "reboot" and len(parts) == 2:
                    nid = int(parts[1])
                    self.mark(f"reboot PX4 #{nid}", "recovery")
                    self.nodes[nid].start()
                    if self.nodes[nid].wait_boot(25.0):
                        time.sleep(2.0)
                        self.nodes[nid].send_cmd("sensor_can_publisher start -1")
                        print(f"[BENCH] PX4 #{nid} reiniciada e conectada!")
                elif op == "takeoff":
                    self.arm_and_takeoff()
                elif op == "land":
                    self.command_land()
                elif op == "fault" and len(parts) >= 3:
                    nid = int(parts[1])
                    mode = " ".join(parts[2:]).lower()
                    if mode in ("gps off", "gps", "off"):
                        self.mark(f"PX4 #{nid}: sensor_gps_sim stop + SIM_BARO_OFF_P 300", "fault")
                        self.nodes[nid].send_cmd("sensor_gps_sim stop")
                        self.nodes[nid].send_cmd("param set SIM_BARO_OFF_P 300")
                        self.sensor_fault[nid] = True
                    elif mode in ("mag", "mag off"):
                        self.mark(f"PX4 #{nid}: SIM_MAG_OFFSET_X 1.5", "fault")
                        self.nodes[nid].send_cmd("param set SIM_MAG_OFFSET_X 1.5")
                        self.sensor_fault[nid] = True
                    elif mode in ("ok", "gps ok", "restore"):
                        self.mark(f"PX4 #{nid}: restore GPS/BARO/MAG", "recovery")
                        self.nodes[nid].send_cmd("param set SIM_BARO_OFF_P 0")
                        self.nodes[nid].send_cmd("param set SIM_MAG_OFFSET_X 0")
                        self.nodes[nid].send_cmd("sensor_gps_sim start")
                        self.sensor_fault[nid] = False
                    else:
                        fcmd = "failure " + mode
                        self.mark(f"PX4 #{nid}: {fcmd}", "fault")
                        self.nodes[nid].send_cmd(fcmd)
                else:
                    print("Comando não reconhecido. Digite 'live', '0: status', 'cut 0', 'quit', etc.")
            except Exception as exc:
                print(f"[ERRO] {exc}")
            sys.stdout.write("tmr-bench> ")
            sys.stdout.flush()

    def get_ui_state(self) -> Dict[str, object]:
        """Retorna snapshot JSON em tempo real para a Interface 3D Wireframe."""
        now = self.sniffer.now_s()
        with self.sniffer._lock:
            latest_s = dict(self.sniffer.latest_score)
            latest_l = dict(self.sniffer.latest_lpi)
            total_pkts = len(self.sniffer.packets)
            hist_copy = {str(i): list(self.sniffer.ui_history[i]) for i in range(3)}
            rates: Dict[int, float] = {}
            for i in range(3):
                ts_q = self.sniffer._recent_ts[i]
                cutoff = now - 1.0
                rates[i] = float(sum(1 for x in ts_q if x >= cutoff))

        nodes_out: Dict[str, Dict[str, object]] = {}
        active_confs: List[int] = []
        actuating_ids: List[int] = []
        max_epoch = 0

        for i in range(3):
            p = latest_s.get(i)
            age_s = (now - p.t_s) if p else 999.0
            online = (p is not None) and (age_s <= 0.35)
            actuating = online and (p.confirmed_leader == i) and (p.voted_leader == i)
            if online and p is not None:
                active_confs.append(p.confirmed_leader)
                max_epoch = max(max_epoch, p.leader_epoch)
                if actuating:
                    actuating_ids.append(i)
            nodes_out[str(i)] = {
                "id": i,
                "online": online,
                "link_up": self.net.link_up.get(i, False),
                "proc_alive": self.nodes[i].alive,
                "rebooting": self._rebooting.get(i, False),
                "sensor_fault": self.sensor_fault.get(i, False),
                "age_ms": age_s * 1000.0 if p else 9999.0,
                "rate_hz": rates[i],
                "raw_score": p.raw_score if (online and p and math.isfinite(p.raw_score)) else 0.0,
                "filtered_score": p.filtered_score if (online and p and math.isfinite(p.filtered_score)) else 0.0,
                "confirmed_leader": p.confirmed_leader if (online and p) else -1,
                "voted_leader": p.voted_leader if (online and p) else -1,
                "leader_epoch": p.leader_epoch if (online and p) else 0,
                "actuating": actuating,
            }

        consensus_leader = self.sniffer.current_consensus_leader(max_age_s=0.35)
        disagreement_now = bool(active_confs) and ((len(set(active_confs)) > 1) or (-1 in active_confs))
        split_brain_now = len(actuating_ids) >= 2

        if self._ui_last_eval_t is not None and now > self._ui_last_eval_t:
            dt_ms = min(500.0, (now - self._ui_last_eval_t) * 1000.0)
            if disagreement_now:
                self._ui_disagreement_ms += dt_ms
            if split_brain_now:
                self._ui_split_brain_ms += dt_ms
        self._ui_last_eval_t = now

        leader_pos = [0.0, 0.0, 0.0]
        leader_q = [1.0, 0.0, 0.0, 0.0]
        lp = latest_l.get(consensus_leader) if consensus_leader >= 0 else None
        if lp is None and latest_l:
            lp = max(latest_l.values(), key=lambda x: x.t_s)
        if lp is not None:
            if all(math.isfinite(v) for v in lp.lpi_pos):
                leader_pos = [lp.lpi_pos[0], lp.lpi_pos[1], lp.lpi_pos[2]]
            if all(math.isfinite(v) for v in lp.lpi_q):
                leader_q = [lp.lpi_q[0], lp.lpi_q[1], lp.lpi_q[2], lp.lpi_q[3]]

        return {
            "now_s": now,
            "total_packets": total_pkts,
            "consensus_leader": consensus_leader,
            "max_epoch": max_epoch,
            "disagreement_now": disagreement_now,
            "split_brain_now": split_brain_now,
            "disagreement_ms": self._ui_disagreement_ms,
            "split_brain_ms": self._ui_split_brain_ms,
            "leader_pos": leader_pos,
            "leader_q": leader_q,
            "altitude_m": max(0.0, -leader_pos[2]),
            "in_flight": (-leader_pos[2]) > 0.35,
            "current_test": self.current_test,
            "current_test_desc": self.current_test_desc,
            "current_test_step": self.current_test_step,
            "nodes": nodes_out,
            "history": hist_copy,
            "events": [{"t_s": e.t_s, "label": e.label, "kind": e.kind} for e in self.events[-60:]],
        }

    def handle_ui_action(self, req: Dict[str, object]) -> Dict[str, object]:
        """Executa ações de controle/injeção de falha vindas da UI Web."""
        action = str(req.get("action", ""))
        try:
            with self._action_lock:
                if action == "cut":
                    nid = int(req["node"])  # type: ignore[arg-type]
                    self.mark(f"UI: cut cable PX4 #{nid}", "fault")
                    self.net.cut_cable(nid)
                    return {"ok": True}
                if action == "replug":
                    nid = int(req["node"])  # type: ignore[arg-type]
                    self.mark(f"UI: replug cable PX4 #{nid}", "recovery")
                    self.net.replug_cable(nid)
                    return {"ok": True}
                if action == "kill":
                    nid = int(req["node"])  # type: ignore[arg-type]
                    self.mark(f"UI: SIGKILL PX4 #{nid}", "fault")
                    self.nodes[nid].kill_hard()
                    self.sensor_fault[nid] = False
                    return {"ok": True, "output": f"[PX4 #{nid}] SIGKILL enviado (energia cortada)."}
                if action == "reboot":
                    nid = int(req["node"])  # type: ignore[arg-type]
                    if self._rebooting.get(nid, False):
                        return {"ok": False, "output": f"[PX4 #{nid}] Reboot já está em andamento..."}
                    if self.nodes[nid].alive:
                        return {"ok": False, "output": f"[PX4 #{nid}] Já está em execução."}
                    self._rebooting[nid] = True
                    self.mark(f"UI: reboot PX4 #{nid} (em andamento...)", "recovery")

                    def _do_reboot(node_idx: int) -> None:
                        try:
                            self.nodes[node_idx].start()
                            if self.nodes[node_idx].wait_boot(25.0):
                                time.sleep(2.0)
                                self.nodes[node_idx].send_cmd("sensor_can_publisher start -1")
                                self.sensor_fault[node_idx] = False
                                self.mark(f"UI: PX4 #{node_idx} reiniciada e online", "recovery")
                            else:
                                self.mark(f"UI: falha ao reiniciar PX4 #{node_idx}", "fault")
                        finally:
                            self._rebooting[node_idx] = False

                    threading.Thread(target=_do_reboot, args=(nid,), daemon=True).start()
                    return {"ok": True, "output": f"Reiniciando PX4 #{nid} em segundo plano..."}
                if action == "fault_on":
                    nid = int(req["node"])  # type: ignore[arg-type]
                    if not self.nodes[nid].alive:
                        return {"ok": False, "output": f"[PX4 #{nid}] Processo desligado (faça Reboot primeiro)."}
                    self.mark(f"UI: GPS stop + BARO +300Pa PX4 #{nid}", "fault")
                    self.nodes[nid].send_cmd("sensor_gps_sim stop")
                    self.nodes[nid].send_cmd("param set SIM_BARO_OFF_P 300")
                    self.sensor_fault[nid] = True
                    return {"ok": True, "output": f"[PX4 #{nid}] Falha injetada: sensor_gps_sim stop + SIM_BARO_OFF_P=300 Pa"}
                if action == "fault_off":
                    nid = int(req["node"])  # type: ignore[arg-type]
                    if not self.nodes[nid].alive:
                        return {"ok": False, "output": f"[PX4 #{nid}] Processo desligado (faça Reboot primeiro)."}
                    self.mark(f"UI: GPS start + BARO 0Pa PX4 #{nid}", "recovery")
                    self.nodes[nid].send_cmd("param set SIM_BARO_OFF_P 0")
                    self.nodes[nid].send_cmd("param set SIM_MAG_OFFSET_X 0")
                    self.nodes[nid].send_cmd("sensor_gps_sim start")
                    self.sensor_fault[nid] = False
                    return {"ok": True, "output": f"[PX4 #{nid}] Sensores restaurados: SIM_BARO_OFF_P=0 + sensor_gps_sim start"}
                if action == "takeoff":
                    self.arm_and_takeoff()
                    return {"ok": True, "output": "Armando e comandando takeoff (5 m) nas Pixhawks vivas..."}
                if action == "land":
                    self.command_land()
                    return {"ok": True, "output": "Comandando pouso (commander land) nas Pixhawks vivas..."}
                if action == "netem":
                    target = str(req.get("target", "all"))
                    delay = max(0.0, float(req.get("delay", 1.0)))  # type: ignore[arg-type]
                    jitter = max(0.0, float(req.get("jitter", 0.5)))  # type: ignore[arg-type]
                    loss = max(0.0, min(100.0, float(req.get("loss", 0.0))))  # type: ignore[arg-type]
                    targets = [0, 1, 2] if target == "all" else [int(target)]
                    kind = "recovery" if (loss == 0 and delay <= 2.0) else "fault"
                    self.mark(f"UI: netem ({target}) {delay}ms±{jitter}ms loss={loss}%", kind)
                    for idx in targets:
                        self.net.set_netem(idx, delay, jitter, loss)
                    return {"ok": True, "output": f"tc netem ({target}): delay={delay}ms ±{jitter}ms, loss={loss}%"}
                if action == "cmd":
                    nid = int(req["node"])  # type: ignore[arg-type]
                    if not self.nodes[nid].alive:
                        return {"ok": False, "output": f"[PX4 #{nid}] Processo desligado (faça Reboot primeiro)."}
                    cmd = str(req.get("cmd", "")).strip()
                    if not cmd:
                        return {"ok": False, "output": "Comando vazio"}
                    out = self.nodes[nid].query_cmd(cmd, wait_s=0.6)
                    return {"ok": True, "output": "\n".join(out) if out else "(sem saída)"}
                return {"ok": False, "error": f"ação desconhecida: {action}"}
        except Exception as exc:
            return {"ok": False, "output": f"ERRO: {exc}"}

    def finalize_reports(self) -> Tuple[Path, Path]:
        score_pkts = [p for p in self.sniffer.packets if p.msg_type == ETH_MSG_EKF_SCORE]
        t0 = score_pkts[0].t_s + 0.5 if score_pkts else 0.0
        t1 = score_pkts[-1].t_s if score_pkts else 1.0
        overall = analyze_window(self.sniffer.packets, t0, max(t0 + 0.1, t1))

        csv_path = self.run_dir / "wire_capture.csv"
        html_path = self.run_dir / "report.html"
        save_wire_csv(csv_path, self.sniffer.packets)
        save_html_report(html_path, self.sniffer.packets, self.events, self.verdicts, overall)

        # Copia .ulg gerados para uma pasta única ulogs/
        ulog_dir = self.run_dir / "ulogs"
        ulog_dir.mkdir(exist_ok=True)
        for i in range(3):
            for ulg in (self.run_dir / f"px4_{i}").rglob("*.ulg"):
                shutil.copy2(ulg, ulog_dir / f"px4_{i}_{ulg.name}")

        return html_path, csv_path


# ============================================================================
# Localização / compilação do GD_sitl_default e CLI
# ============================================================================

def find_or_build_sitl(repo_root: Path, build_dir: Path, force_build: bool) -> Tuple[Path, Path]:
    candidates = [
        build_dir,
        repo_root / "build" / "GD_sitl_tmr_bench",
        repo_root / "build" / "GD_sitl_default",
    ]
    if not force_build:
        for c in candidates:
            px4_bin = c / "bin" / "px4"
            etc_dir = c / "etc"
            if px4_bin.exists() and etc_dir.exists():
                return px4_bin, etc_dir

    print(f"[BUILD] Compilando GD_sitl_tmr_bench em {build_dir} (source: {repo_root})...")
    build_dir.mkdir(parents=True, exist_ok=True)
    cmake_env = os.environ.copy()
    cmake_extra: List[str] = []
    for venv_py in (
        Path("/home/russi/venv-ardupilot/bin/python3"),
        Path.home() / "venv-ardupilot" / "bin" / "python3",
    ):
        if venv_py.exists():
            cmake_extra.append(f"-DPYTHON_EXECUTABLE={venv_py}")
            cmake_env["PATH"] = f"{venv_py.parent}:{cmake_env.get('PATH', '')}"
            break

    if not (build_dir / "build.ninja").exists():
        subprocess.run(
            ["cmake", "-G", "Ninja", "-S", str(repo_root), "-B", str(build_dir), "-DCONFIG=GD_sitl_tmr_bench"] + cmake_extra,
            check=True,
            env=cmake_env,
        )
    jobs = str(max(2, (os.cpu_count() or 4)))
    subprocess.run(["cmake", "--build", str(build_dir), "-j", jobs], check=True, env=cmake_env)
    return build_dir / "bin" / "px4", build_dir / "etc"


def main() -> None:
    if os.geteuid() != 0:
        raise SystemExit(
            "ERRO: Esta bancada precisa de root no Linux/WSL para criar o switch Ethernet virtual "
            "(br-tmr + ip netns + tc netem).\n"
            "Execute via: wsl -u root -e python3 tools/tmr_sitl_bench/tmr_bench.py ..."
        )

    repo_root = Path(__file__).resolve().parents[2]
    default_build = Path("/home/russi/gd_sitl_build")
    if not default_build.parent.exists():
        default_build = Path("/tmp/gd_sitl_build")

    parser = argparse.ArgumentParser(description="Bancada Real 3× Pixhawk em Ethernet Virtual (GD350)")
    parser.add_argument(
        "--test",
        default=None,
        help="Testes automáticos: all, ou lista separada por vírgula (pode combinar com --ui para assistir ao vivo)",
    )
    parser.add_argument("--interactive", action="store_true", help="Abre console interativo + Interface Web 3D com as 3 Pixhawks ao vivo")
    parser.add_argument("--ui", action="store_true", help="Ativa a Interface Web 3D Wireframe (sozinha ou junto com --test)")
    parser.add_argument("--no-ui", action="store_true", help="Desabilita a Interface Web 3D no modo --interactive")
    parser.add_argument("--port", type=int, default=8765, help="Porta HTTP da Interface Web 3D (default: 8765)")
    parser.add_argument("--build", action="store_true", help="Recompila GD_sitl_tmr_bench antes de iniciar")
    parser.add_argument("--build-dir", default=str(default_build), help="Diretório de build do GD_sitl_default")
    parser.add_argument("--out-dir", default=str(repo_root / "tmr_bench_runs"), help="Diretório para relatórios/logs")
    parser.add_argument("--delay-ms", type=float, default=1.0, help="Latência base do switch virtual em ms (default: 1.0)")
    parser.add_argument("--jitter-ms", type=float, default=0.5, help="Jitter base em ms (default: 0.5)")
    parser.add_argument("--loss-pct", type=float, default=0.0, help="Perda base de pacote UDP em %% (default: 0.0)")
    args = parser.parse_args()

    px4_bin, etc_dir = find_or_build_sitl(repo_root, Path(args.build_dir), args.build)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = Path(args.out_dir) / stamp

    bench = TmrHardwareBench(
        px4_bin=px4_bin,
        etc_dir=etc_dir,
        run_dir=run_dir,
        delay_ms=args.delay_ms,
        jitter_ms=args.jitter_ms,
        loss_pct=args.loss_pct,
    )

    test_map = {
        "steady": bench.test_steady,
        "cable_cut": bench.test_cable_cut,
        "kill_leader": bench.test_kill_leader,
        "gps_fault": bench.test_gps_fault,
        "net_stress": bench.test_net_stress,
        "double_fail": bench.test_double_fail,
        "inflight": bench.test_inflight_failover,
    }
    test_titles = {
        "steady": "Steady-State — Consenso Nominal (3/3)",
        "cable_cut": "Cable Cut — Corte e Reconexão de Cabo Ethernet",
        "kill_leader": "Kill Leader — Queda Súbita de Energia (SIGKILL)",
        "gps_fault": "GPS + Baro Fault — Falha de Sensores no Líder",
        "net_stress": "Network Stress — Latência e Perda UDP (tc netem)",
        "double_fail": "Double Fail — Falha Dupla Sequencial (3→2→1)",
        "inflight": "In-Flight Failover — Voo 5m + GPS/Baro + SIGKILL",
    }

    def _sig_to_kbint(signum: int, _frame: object) -> None:
        raise KeyboardInterrupt(f"Signal {signum}")

    signal.signal(signal.SIGTERM, _sig_to_kbint)
    signal.signal(signal.SIGHUP, _sig_to_kbint)

    ui_server = None
    try:
        run_tests_mode = (args.test is not None) or (not args.ui and not args.interactive)
        enable_ui = args.ui or (args.interactive and not args.no_ui)
        if enable_ui:
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            from tmr_ui import TmrWebUiServer
            ui_server = TmrWebUiServer(bench, port=args.port)
            ui_server.start()

        bench.start_cluster()

        if run_tests_mode:
            test_spec = args.test if args.test is not None else "all"
            selected = list(test_map.keys()) if test_spec == "all" else [t.strip() for t in test_spec.split(",") if t.strip()]
            for idx, tname in enumerate(selected, start=1):
                if tname not in test_map:
                    raise SystemExit(f"Teste desconhecido: {tname}. Opções: {', '.join(test_map.keys())}")
                if ui_server and ui_server.shutdown_requested.is_set():
                    print("[UI] Suíte interrompida pelo botão Encerrar.")
                    break
                bench.current_test = f"{tname} ({idx}/{len(selected)})"
                bench.current_test_desc = test_titles.get(tname, tname)
                bench.current_test_step = "Iniciando teste..."
                verdict = test_map[tname]()
                status_str = "PASS" if verdict.passed else "FAIL"
                bench.current_test_step = f"[{status_str}] {verdict.summary}"
                print(f"  => [{status_str}] {verdict.name}: {verdict.summary}")
            if ui_server and not ui_server.shutdown_requested.is_set():
                bench.current_test = "Suíte Concluída"
                bench.current_test_desc = f"{len(bench.verdicts)} teste(s) finalizado(s)"
                bench.mark("Suíte automática concluída!", "phase")
                time.sleep(2.5)
        elif args.interactive:
            bench.current_test = "Modo Interativo"
            bench.current_test_desc = "Controle manual via Console NSH + UI Web 3D"
            bench.current_test_step = "Aguardando comandos do operador"
            bench.interactive_shell(shutdown_event=ui_server.shutdown_requested if ui_server else None)
        elif args.ui:
            bench.current_test = "Modo UI Livre"
            bench.current_test_desc = "Injeção de falhas e voo sob demanda pela UI Web 3D"
            bench.current_test_step = "Pronto — use os botões da interface"
            print(f"[UI] Abra http://localhost:{args.port} no navegador (Ctrl+C ou botão 'Encerrar' na UI para parar).")
            try:
                while not ui_server.shutdown_requested.is_set():  # type: ignore[union-attr]
                    time.sleep(0.25)
            except KeyboardInterrupt:
                print("\n[UI] Interrompido pelo usuário.")
    finally:
        if ui_server:
            ui_server.stop()
        bench.stop_cluster()
        html_path, csv_path = bench.finalize_reports()
        print("\n================= RESUMO FINAL =================")
        all_pass = True
        for v in bench.verdicts:
            tag = "PASS" if v.passed else "FAIL"
            all_pass = all_pass and v.passed
            print(f"  [{tag}] {v.name:<12} — {v.summary}")
        print(f"Relatório HTML/SVG : {html_path}")
        print(f"Captura CSV do fio : {csv_path}")
        print(f"Logs ULog + NSH    : {run_dir}")
        print("================================================")
        if bench.verdicts and not all_pass:
            sys.exit(2)


if __name__ == "__main__":
    main()
