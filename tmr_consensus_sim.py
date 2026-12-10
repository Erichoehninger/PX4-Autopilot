#!/usr/bin/env python3
"""
GD350 TMR Consensus Simulator & Analyzer
========================================

Simulador discreto de eventos (3 controladoras PX4 em rede Ethernet UDP) para
analisar consenso, tempo de transição pós-eleição, split-brain (múltiplos
líderes atuando nos motores simultaneamente) e failover por queda de nó.

Compara 3 estratégias:
  1. current      - Algoritmo atual em sensor_can_publisher.cpp
                    (maybe_update_leader incremental + update_leader_with_self,
                     sem histerese, sem holdoff, sem quórum)
  2. global_hyst  - Reavaliação global de todos os peers + EMA assimétrica +
                    histerese + holdoff + desempate determinístico por menor ID
  3. quorum_tmr   - Estratégia global_hyst + Quórum 2-de-3 (voto explícito no
                    pacote UDP) + step-down imediato anti-split-brain

Uso:
  python3 tmr_consensus_sim.py
  python3 tmr_consensus_sim.py --scenario all --runs 30
  python3 tmr_consensus_sim.py --scenario crossing --plot
  python3 tmr_consensus_sim.py --scenario fault --period-ms 20 --loss 0.03
  python3 tmr_consensus_sim.py --ulog caminho/para/log.ulg --plot
  python3 tmr_consensus_sim.py --scenario all --csv resultados.csv
"""

from __future__ import annotations

import argparse
import csv
import heapq
import math
import random
import statistics
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple


# ============================================================================
# Configuração da rede e do consenso
# ============================================================================

@dataclass
class SimConfig:
    num_nodes: int = 3
    duration_s: float = 4.0
    loop_period_ms: float = 20.0        # 50 Hz (usleep(20000) atual)
    loop_jitter_ms: float = 1.5         # jitter do escalonador / PX4_INFO
    net_delay_min_ms: float = 0.5       # latência mínima switch Ethernet
    net_delay_max_ms: float = 3.0       # latência máxima switch Ethernet
    packet_loss: float = 0.01           # taxa de perda UDP (ex: 0.01 = 1%)
    peer_timeout_ms: float = 100.0      # PEER_TIMEOUT_US = 100 ms

    # Parâmetros das estratégias melhoradas (global_hyst / quorum_tmr)
    ema_alpha_up: float = 0.85          # reação rápida quando score PIORA
    ema_alpha_down: float = 0.25        # suavização quando score MELHORA
    hysteresis_margin: float = 0.08     # margem mínima para desafiar líder atual
    holdoff_ms: float = 250.0           # tempo mínimo entre trocas normais
    emergency_score: float = 0.75       # acima disso, ignora holdoff (emergência)
    tie_eps: float = 1e-4               # tolerância para desempate por menor ID
    quorum_hold_ms: float = 60.0        # tempo máximo mantendo líder anterior sem quórum

    # Taxa de amostragem das métricas (ms)
    sample_step_ms: float = 1.0


# ============================================================================
# Cenários de teste (perfis de score de EKF ao longo do tempo)
# ============================================================================

@dataclass
class Scenario:
    name: str
    description: str
    score_fn: Callable[[int, float, random.Random], float]
    alive_fn: Callable[[int, float], bool]
    event_time_s: float                 # instante do evento principal (fault/crossing/crash)
    expected_new_leader: Optional[int]  # líder esperado após o evento
    duration_s: float = 4.0


def make_scenarios() -> Dict[str, Scenario]:
    """Cenários representativos dos testes em bancada/voo do GD350."""

    # 1) Cruzamento gradual de scores com ruído típico de inovação do EKF
    #    Nó 0 começa melhor (0.25) e degrada suavemente até 0.55 entre t=1.0s e t=1.8s.
    #    Nó 1 fica estável em 0.35 e Nó 2 em 0.42. Todos têm ruído gaussiano sigma=0.025.
    def crossing_score(node_id: int, t: float, rng: random.Random) -> float:
        noise = rng.gauss(0.0, 0.025)
        if node_id == 0:
            if t < 1.0:
                base = 0.25
            elif t < 1.8:
                base = 0.25 + 0.30 * ((t - 1.0) / 0.8)
            else:
                base = 0.55
        elif node_id == 1:
            base = 0.35
        else:
            base = 0.42
        return max(0.01, base + noise)

    # 2) Degradação súbita do líder (injeção de falha de sensor / GPS glitch)
    #    Nó 0 salta de 0.20 -> 0.90 em t=1.0s. Nó 1=0.30, Nó 2=0.34 (muito próximos).
    def fault_score(node_id: int, t: float, rng: random.Random) -> float:
        noise = rng.gauss(0.0, 0.015)
        if node_id == 0:
            base = 0.20 if t < 1.0 else 0.90
        elif node_id == 1:
            base = 0.30
        else:
            base = 0.34
        return max(0.01, base + noise)

    # 3) Queda abrupta / desconexão do líder em t=1.0s
    #    Nó 0 para de transmitir; Nó 1 (0.30) deve assumir sobre Nó 2 (0.36).
    def crash_score(node_id: int, t: float, rng: random.Random) -> float:
        noise = rng.gauss(0.0, 0.015)
        bases = [0.20, 0.30, 0.36]
        return max(0.01, bases[node_id] + noise)

    def crash_alive(node_id: int, t: float) -> bool:
        return not (node_id == 0 and t >= 1.0)

    # 4) Scores muito próximos (regime estacionário ruidoso — mede chattering pós-eleição)
    #    Nó 0 ~0.30, Nó 1 ~0.31, Nó 2 ~0.32 com ruído sigma=0.025.
    def close_scores(node_id: int, t: float, rng: random.Random) -> float:
        noise = rng.gauss(0.0, 0.025)
        bases = [0.30, 0.31, 0.32]
        return max(0.01, bases[node_id] + noise)

    # 5) Pós-eleição com recuperação transitória (glitch duplo / bounce)
    #    Nó 0 falha em t=1.0s (0.20->0.85), melhora brevemente em t=1.15s (0.28)
    #    e piora novamente em t=1.25s (0.85). Simula instabilidade pós-eleição.
    def bounce_score(node_id: int, t: float, rng: random.Random) -> float:
        noise = rng.gauss(0.0, 0.015)
        if node_id == 0:
            if t < 1.0:
                base = 0.20
            elif t < 1.15:
                base = 0.85
            elif t < 1.25:
                base = 0.28
            else:
                base = 0.85
        elif node_id == 1:
            base = 0.30
        else:
            base = 0.38
        return max(0.01, base + noise)

    always_alive = lambda node_id, t: True

    return {
        "crossing": Scenario(
            name="crossing",
            description="Cruzamento gradual de score com ruído EKF (chattering/transição)",
            score_fn=crossing_score,
            alive_fn=always_alive,
            event_time_s=1.0,
            expected_new_leader=1,
            duration_s=3.5,
        ),
        "fault": Scenario(
            name="fault",
            description="Falha súbita do líder (0.20 -> 0.90 em t=1.0s, peers próximos)",
            score_fn=fault_score,
            alive_fn=always_alive,
            event_time_s=1.0,
            expected_new_leader=1,
            duration_s=3.0,
        ),
        "crash": Scenario(
            name="crash",
            description="Queda/desconexão abrupta do líder em t=1.0s (timeout failover)",
            score_fn=crash_score,
            alive_fn=crash_alive,
            event_time_s=1.0,
            expected_new_leader=1,
            duration_s=3.0,
        ),
        "close": Scenario(
            name="close",
            description="Regime estacionário com scores muito próximos + ruído",
            score_fn=close_scores,
            alive_fn=always_alive,
            event_time_s=0.5,
            expected_new_leader=None,
            duration_s=4.0,
        ),
        "bounce": Scenario(
            name="bounce",
            description="Falha com oscilação transitória pós-eleição (bounce em t=1.0..1.25s)",
            score_fn=bounce_score,
            alive_fn=always_alive,
            event_time_s=1.0,
            expected_new_leader=1,
            duration_s=3.0,
        ),
    }


def make_ulog_scenario(ulog_path: str) -> Scenario:
    """Cria um cenário a partir de um arquivo .ulg real contendo tópicos ekf_score."""
    try:
        from pyulog import ULog
    except ImportError as exc:
        raise RuntimeError(
            "pyulog não está instalado neste Python. Instale com: pip install pyulog"
        ) from exc

    ulog = ULog(ulog_path)
    datasets = [d for d in ulog.data_list if d.name == "ekf_score"]
    if not datasets:
        raise RuntimeError(f"Nenhum tópico ekf_score encontrado em {ulog_path}")

    traces: Dict[int, Tuple[List[float], List[float]]] = {}
    t_min = float("inf")
    t_max = 0.0

    for idx, ds in enumerate(datasets[:3]):
        d = ds.data
        ts = [float(x) * 1e-6 for x in d["timestamp"]]
        t_min = min(t_min, ts[0])
        t_max = max(t_max, ts[-1])
        scores: List[float] = []
        n = len(ts)
        for k in range(n):
            s = 0.0
            for field_name, w in [
                ("pos_test", 1.0),
                ("hgt_test", 0.5),
                ("hdg_test", 0.5),
                ("pos_var", 0.2),
                ("vel_var", 0.2),
            ]:
                val = float(d[field_name][k])
                if math.isfinite(val):
                    s += w * val
            scores.append(s)
        traces[idx] = (ts, scores)

    # Normaliza tempo para começar em 0
    norm_traces: Dict[int, Tuple[List[float], List[float]]] = {}
    for nid, (ts, sc) in traces.items():
        norm_traces[nid] = ([x - t_min for x in ts], sc)

    duration = max(1.0, t_max - t_min)

    def interp_score(node_id: int, t: float, rng: random.Random) -> float:
        if node_id not in norm_traces:
            return 999.0
        ts, sc = norm_traces[node_id]
        if t <= ts[0]:
            return sc[0]
        if t >= ts[-1]:
            return sc[-1]
        # busca binária simples
        lo, hi = 0, len(ts) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if ts[mid] <= t:
                lo = mid
            else:
                hi = mid
        dt = ts[hi] - ts[lo]
        frac = (t - ts[lo]) / dt if dt > 0 else 0.0
        return sc[lo] + frac * (sc[hi] - sc[lo])

    return Scenario(
        name=f"ulog({ulog_path})",
        description=f"Replay de log real {ulog_path} ({len(norm_traces)} instâncias)",
        score_fn=interp_score,
        alive_fn=lambda node_id, t: node_id in norm_traces,
        event_time_s=0.0,
        expected_new_leader=None,
        duration_s=duration,
    )


# ============================================================================
# Pacote UDP e estado dos nós
# ============================================================================

@dataclass
class UdpPacket:
    sender_id: int
    score: float
    voted_leader_id: int
    confirmed_leader_id: int
    leader_epoch: int
    send_time_ms: float


@dataclass
class PeerEntry:
    score: float
    voted_leader_id: int
    confirmed_leader_id: int
    leader_epoch: int
    last_rx_ms: float


class SimNode:
    """Simula um nó PX4 rodando uma das 3 estratégias de consenso."""

    def __init__(self, node_id: int, strategy: str, cfg: SimConfig):
        self.node_id = node_id
        self.strategy = strategy
        self.cfg = cfg

        self.peers: Dict[int, PeerEntry] = {}
        self.rx_queue: List[UdpPacket] = []

        # Estado do algoritmo 'current'
        self.leader_id: int = -1
        self.leader_score: float = float("inf")
        self.leader_lost: bool = False

        # Estado dos algoritmos melhorados
        self.filtered_score: Optional[float] = None
        self.voted_leader_id: int = -1
        self.confirmed_leader_id: int = -1
        self.leader_epoch: int = 0
        self.last_leader_change_ms: float = -1e9
        self.last_quorum_ms: float = -1e9

        # Saída observável
        self.reported_leader_id: int = -1
        self.is_actuating: bool = False
        self.last_raw_score: float = 0.0

    # --- Filtro EMA assimétrica ---
    def _filter_score(self, raw_score: float) -> float:
        if self.filtered_score is None:
            self.filtered_score = raw_score
        else:
            alpha = (
                self.cfg.ema_alpha_up
                if raw_score > self.filtered_score
                else self.cfg.ema_alpha_down
            )
            self.filtered_score = alpha * raw_score + (1.0 - alpha) * self.filtered_score
        return self.filtered_score

    # --- Algoritmo 1: CURRENT (espelho fiel de sensor_can_publisher.cpp) ---
    def _current_maybe_update_leader(self, candidate_id: int, candidate_val: float) -> None:
        if self.leader_id < 0:
            self.leader_id = candidate_id
            self.leader_score = candidate_val
            return
        if candidate_id == self.leader_id:
            self.leader_score = candidate_val
            return
        if candidate_val < self.leader_score:
            self.leader_id = candidate_id
            self.leader_score = candidate_val

    def _current_elect_from_scratch(self, self_score: float) -> None:
        best_score = self_score
        best_id = self.node_id
        for pid, peer in self.peers.items():
            if peer.score < best_score:
                best_score = peer.score
                best_id = pid
        self.leader_id = best_id
        self.leader_score = best_score

    def _current_update_leader_with_self(self, self_score: float) -> None:
        if self.leader_id < 0 or self.leader_lost:
            self._current_elect_from_scratch(self_score)
            self.leader_lost = False
            return
        if self.node_id == self.leader_id:
            self.leader_score = self_score
        elif self_score < self.leader_score:
            self.leader_id = self.node_id
            self.leader_score = self_score

    def _step_current(self, now_ms: float, raw_score: float) -> UdpPacket:
        # 1. Monta e envia pacote com o próprio score (antes de receber!)
        pkt = UdpPacket(
            sender_id=self.node_id,
            score=raw_score,
            voted_leader_id=self.leader_id,
            confirmed_leader_id=self.leader_id,
            leader_epoch=0,
            send_time_ms=now_ms,
        )

        # 2. receive_messages(): processa na ordem de chegada
        for rx in self.rx_queue:
            if rx.sender_id == self.node_id:
                continue
            self.peers[rx.sender_id] = PeerEntry(
                score=rx.score,
                voted_leader_id=rx.voted_leader_id,
                confirmed_leader_id=rx.confirmed_leader_id,
                leader_epoch=rx.leader_epoch,
                last_rx_ms=now_ms,
            )
            self._current_maybe_update_leader(rx.sender_id, rx.score)
        self.rx_queue.clear()

        # 3. remove_stale_peers()
        stale = [
            pid for pid, p in self.peers.items()
            if (now_ms - p.last_rx_ms) > self.cfg.peer_timeout_ms
        ]
        for pid in stale:
            if pid == self.leader_id:
                self.leader_lost = True
            del self.peers[pid]

        # 4. update_leader_with_self()
        self._current_update_leader_with_self(raw_score)

        self.reported_leader_id = self.leader_id
        self.is_actuating = (self.leader_id == self.node_id)
        return pkt

    # --- Helpers para estratégias melhoradas ---
    def _drain_rx_and_prune(self, now_ms: float) -> None:
        for rx in self.rx_queue:
            if rx.sender_id == self.node_id:
                continue
            self.peers[rx.sender_id] = PeerEntry(
                score=rx.score,
                voted_leader_id=rx.voted_leader_id,
                confirmed_leader_id=rx.confirmed_leader_id,
                leader_epoch=rx.leader_epoch,
                last_rx_ms=now_ms,
            )
        self.rx_queue.clear()

        stale = [
            pid for pid, p in self.peers.items()
            if (now_ms - p.last_rx_ms) > self.cfg.peer_timeout_ms
        ]
        for pid in stale:
            del self.peers[pid]

    def _select_best_candidate(
        self,
        now_ms: float,
        self_score: float,
        reference_leader: int,
    ) -> int:
        """
        Avaliação global determinística sobre todos os nós vivos (self + peers),
        com histerese, holdoff (ignorado em emergência/queda) e desempate por menor ID.
        """
        candidates: Dict[int, float] = {self.node_id: self_score}
        for pid, p in self.peers.items():
            candidates[pid] = p.score

        # Melhor candidato absoluto (desempate determinístico pelo menor ID)
        best_id = min(
            candidates.keys(),
            key=lambda nid: (round(candidates[nid] / self.cfg.tie_eps), nid),
        )
        best_score = candidates[best_id]

        # Se não há líder de referência ou ele caiu (timeout), troca imediata
        if reference_leader < 0 or reference_leader not in candidates:
            return best_id

        cur_score = candidates[reference_leader]
        if best_id == reference_leader:
            return reference_leader

        # Emergência: líder atual degradou severamente -> ignora holdoff
        if cur_score >= self.cfg.emergency_score and best_score < cur_score - 0.02:
            return best_id

        # Troca normal: exige margem de histerese + holdoff
        holdoff_ok = (now_ms - self.last_leader_change_ms) >= self.cfg.holdoff_ms
        margin_ok = best_score < (cur_score - self.cfg.hysteresis_margin)

        if holdoff_ok and margin_ok:
            return best_id

        return reference_leader

    # --- Algoritmo 2: GLOBAL_HYST (global + EMA assimétrica + histerese + holdoff) ---
    def _step_global_hyst(self, now_ms: float, raw_score: float) -> UdpPacket:
        filt_score = self._filter_score(raw_score)
        self._drain_rx_and_prune(now_ms)

        new_leader = self._select_best_candidate(now_ms, filt_score, self.leader_id)
        if new_leader != self.leader_id:
            self.leader_id = new_leader
            self.last_leader_change_ms = now_ms

        self.reported_leader_id = self.leader_id
        self.is_actuating = (self.leader_id == self.node_id)

        return UdpPacket(
            sender_id=self.node_id,
            score=filt_score,
            voted_leader_id=self.leader_id,
            confirmed_leader_id=self.leader_id,
            leader_epoch=0,
            send_time_ms=now_ms,
        )

    # --- Algoritmo 3: QUORUM_TMR (quórum 2-de-3 + epoch + step-down anti-split-brain) ---
    def _step_quorum_tmr(self, now_ms: float, raw_score: float) -> UdpPacket:
        filt_score = self._filter_score(raw_score)
        self._drain_rx_and_prune(now_ms)

        alive_ids = {self.node_id} | set(self.peers.keys())

        # 0. Se o líder confirmado anterior caiu (timeout), invalida imediatamente
        if self.confirmed_leader_id >= 0 and self.confirmed_leader_id not in alive_ids:
            self.confirmed_leader_id = -1

        # 1. Sincroniza (epoch, confirmed_leader_id) com peers vivos que já tenham quórum mais recente
        for p in self.peers.values():
            if p.confirmed_leader_id in alive_ids:
                if (
                    p.leader_epoch > self.leader_epoch
                    or (p.leader_epoch == self.leader_epoch and self.confirmed_leader_id < 0)
                ):
                    self.confirmed_leader_id = p.confirmed_leader_id
                    self.leader_epoch = p.leader_epoch
                    self.last_leader_change_ms = now_ms
                    self.last_quorum_ms = now_ms

        # 2. Calcula o voto local:
        #    - Se existe líder confirmado pelo quórum, aplica histerese + holdoff para protegê-lo.
        #    - Se NÃO existe líder confirmado (boot / queda / sem quórum), vota de forma
        #      puramente determinística (sem histerese assimétrica, evitando deadlock).
        if self.confirmed_leader_id >= 0:
            self.voted_leader_id = self._select_best_candidate(
                now_ms, filt_score, self.confirmed_leader_id
            )
        else:
            candidates: Dict[int, float] = {self.node_id: filt_score}
            for pid, p in self.peers.items():
                candidates[pid] = p.score
            # Quantização suave (0.04) apenas na eleição sem líder para garantir que
            # nós com leituras ruidosas muito próximas desempatem pelo mesmo menor ID em 1 ciclo.
            self.voted_leader_id = min(
                candidates.keys(),
                key=lambda nid: (round(candidates[nid] / 0.04), nid),
            )

        # 3. Contabiliza votos dos nós vivos (self + peers)
        votes: Dict[int, int] = {}
        votes[self.voted_leader_id] = votes.get(self.voted_leader_id, 0) + 1
        for p in self.peers.values():
            if p.voted_leader_id in alive_ids:
                votes[p.voted_leader_id] = votes.get(p.voted_leader_id, 0) + 1

        n_alive = len(alive_ids)
        quorum = (n_alive // 2) + 1  # 3->2, 2->2, 1->1

        quorum_winner: Optional[int] = None
        for cid in sorted(votes.keys()):
            if cid in alive_ids and votes[cid] >= quorum:
                quorum_winner = cid
                break

        if quorum_winner is not None:
            if quorum_winner != self.confirmed_leader_id:
                self.confirmed_leader_id = quorum_winner
                self.leader_epoch += 1
                self.last_leader_change_ms = now_ms
            self.last_quorum_ms = now_ms
        else:
            # Sem quórum por mais de quorum_hold_ms: invalida o líder para forçar
            # reeleição determinística sem histerese (nunca promove self unilateralmente).
            if (now_ms - self.last_quorum_ms) > self.cfg.quorum_hold_ms:
                self.confirmed_leader_id = -1

        self.reported_leader_id = self.confirmed_leader_id

        # Regra anti-split-brain:
        # Um nó só atua se for o líder confirmado pelo quórum E ainda votar em si mesmo
        # (se detectar degradação própria, cede o controle imediatamente).
        self.is_actuating = (
            self.confirmed_leader_id == self.node_id
            and self.voted_leader_id == self.node_id
        )

        return UdpPacket(
            sender_id=self.node_id,
            score=filt_score,
            voted_leader_id=self.voted_leader_id,
            confirmed_leader_id=self.confirmed_leader_id,
            leader_epoch=self.leader_epoch,
            send_time_ms=now_ms,
        )

    def step(self, now_ms: float, raw_score: float) -> UdpPacket:
        self.last_raw_score = raw_score
        if self.strategy == "current":
            return self._step_current(now_ms, raw_score)
        if self.strategy == "global_hyst":
            return self._step_global_hyst(now_ms, raw_score)
        if self.strategy == "quorum_tmr":
            return self._step_quorum_tmr(now_ms, raw_score)
        raise ValueError(f"Estratégia desconhecida: {self.strategy}")


# ============================================================================
# Motor de simulação discreta de eventos + métricas
# ============================================================================

@dataclass
class RunMetrics:
    strategy: str
    scenario: str
    disagreement_ms: float
    disagreement_pct: float
    dual_leader_ms: float          # >= 2 nós atuando nos ESCs ao mesmo tempo!
    zero_leader_ms: float          # 0 nós atuando nos ESCs
    total_switches: int            # trocas de líder somadas nos 3 nós após warmup
    post_event_switches: int       # trocas após event_time_s
    transition_duration_ms: float  # tempo entre a 1ª troca pós-evento e a estabilização em consenso
    first_reaction_ms: float       # latência da 1ª troca após event_time_s


@dataclass
class RunTrace:
    times_s: List[float] = field(default_factory=list)
    leaders: Dict[int, List[int]] = field(default_factory=dict)
    actuating: Dict[int, List[int]] = field(default_factory=dict)
    scores: Dict[int, List[float]] = field(default_factory=dict)
    disagreement: List[bool] = field(default_factory=list)
    dual_leader: List[bool] = field(default_factory=list)


def run_simulation(
    scenario: Scenario,
    strategy: str,
    cfg: SimConfig,
    seed: int = 42,
    record_trace: bool = False,
) -> Tuple[RunMetrics, Optional[RunTrace]]:
    rng = random.Random(seed)
    nodes = [SimNode(i, strategy, cfg) for i in range(cfg.num_nodes)]

    duration_ms = scenario.duration_s * 1000.0
    # Heap de eventos: (time_ms, seq, event_type, payload)
    # event_type: 0 = RX_PKT, 1 = NODE_TICK, 2 = SAMPLE
    events: List[Tuple[float, int, int, object]] = []
    seq = 0

    def push(t_ms: float, etype: int, payload: object) -> None:
        nonlocal seq
        if t_ms <= duration_ms:
            heapq.heappush(events, (t_ms, seq, etype, payload))
            seq += 1

    # Fases iniciais aleatórias [0, loop_period_ms) simulando boot assíncrono
    for i in range(cfg.num_nodes):
        phase = rng.uniform(0.0, cfg.loop_period_ms)
        push(phase, 1, i)

    # Amostragem uniforme para cálculo preciso de métricas temporais
    t_sample = 0.0
    while t_sample <= duration_ms:
        push(t_sample, 2, None)
        t_sample += cfg.sample_step_ms

    warmup_ms = 200.0
    event_ms = scenario.event_time_s * 1000.0

    trace = RunTrace(
        leaders={i: [] for i in range(cfg.num_nodes)},
        actuating={i: [] for i in range(cfg.num_nodes)},
        scores={i: [] for i in range(cfg.num_nodes)},
    ) if record_trace else None

    # Contadores de métricas
    valid_samples = 0
    disagreement_samples = 0
    dual_leader_samples = 0
    zero_leader_samples = 0

    prev_leader = [-1] * cfg.num_nodes
    total_switches = 0
    post_event_switches = 0

    # Para medir o período de transição pós-eleição:
    # instante da 1ª mudança após event_ms até o último instante de discordância/troca
    # antes de todos os nós vivos ficarem estáveis no mesmo líder
    post_event_samples: List[Tuple[float, Tuple[int, ...], bool]] = []

    while events:
        now_ms, _, etype, payload = heapq.heappop(events)

        if etype == 0:
            dst_id, pkt = payload  # type: ignore[misc]
            if scenario.alive_fn(dst_id, now_ms / 1000.0):
                nodes[dst_id].rx_queue.append(pkt)

        elif etype == 1:
            nid: int = payload  # type: ignore[assignment]
            t_s = now_ms / 1000.0
            if scenario.alive_fn(nid, t_s):
                raw_score = scenario.score_fn(nid, t_s, rng)
                pkt = nodes[nid].step(now_ms, raw_score)

                # Conta trocas de líder neste nó
                cur_l = nodes[nid].reported_leader_id
                if now_ms >= warmup_ms and prev_leader[nid] >= 0 and cur_l != prev_leader[nid]:
                    total_switches += 1
                    if now_ms >= event_ms:
                        post_event_switches += 1
                prev_leader[nid] = cur_l

                # Broadcast UDP para os outros nós com atraso + perda
                for dst in range(cfg.num_nodes):
                    if dst == nid:
                        continue
                    if rng.random() >= cfg.packet_loss:
                        delay = rng.uniform(cfg.net_delay_min_ms, cfg.net_delay_max_ms)
                        push(now_ms + delay, 0, (dst, pkt))
            else:
                # Nó morto/desconectado para de atuar
                nodes[nid].is_actuating = False
                nodes[nid].reported_leader_id = -1

            jitter = rng.uniform(-cfg.loop_jitter_ms, cfg.loop_jitter_ms)
            next_t = now_ms + max(2.0, cfg.loop_period_ms + jitter)
            push(next_t, 1, nid)

        elif etype == 2:
            t_s = now_ms / 1000.0
            alive_nodes = [n for n in nodes if scenario.alive_fn(n.node_id, t_s)]
            alive_leaders = tuple(n.reported_leader_id for n in alive_nodes)
            act_count = sum(1 for n in alive_nodes if n.is_actuating)
            disagree = (len(set(alive_leaders)) > 1) or (-1 in alive_leaders)
            dual = act_count >= 2

            if now_ms >= warmup_ms:
                valid_samples += 1
                if disagree:
                    disagreement_samples += 1
                if dual:
                    dual_leader_samples += 1
                if act_count == 0:
                    zero_leader_samples += 1

            if now_ms >= event_ms:
                post_event_samples.append((now_ms, alive_leaders, disagree))

            if trace is not None:
                trace.times_s.append(t_s)
                for n in nodes:
                    alive = scenario.alive_fn(n.node_id, t_s)
                    trace.leaders[n.node_id].append(n.reported_leader_id if alive else -1)
                    trace.actuating[n.node_id].append(1 if (alive and n.is_actuating) else 0)
                    trace.scores[n.node_id].append(n.last_raw_score if alive else float("nan"))
                trace.disagreement.append(disagree)
                trace.dual_leader.append(dual)

    # Calcula duração do período de transição pós-evento:
    # Desde a 1ª divergência ou 1ª mudança do líder inicial após event_ms
    # até o instante em que todos os nós vivos entram em acordo permanente (no final)
    first_change_ms: Optional[float] = None
    last_unstable_ms: Optional[float] = None

    if post_event_samples:
        initial_tuple = post_event_samples[0][1]
        final_tuple = post_event_samples[-1][1]
        final_agreed = len(set(final_tuple)) == 1 and final_tuple[0] >= 0

        for t_ms, l_tuple, disagree in post_event_samples:
            if first_change_ms is None and (disagree or l_tuple != initial_tuple):
                first_change_ms = t_ms
            if disagree or (final_agreed and l_tuple != final_tuple):
                last_unstable_ms = t_ms

    if first_change_ms is not None and last_unstable_ms is not None and last_unstable_ms >= first_change_ms:
        transition_ms = last_unstable_ms - first_change_ms
        first_reaction_ms = first_change_ms - event_ms
    else:
        transition_ms = 0.0
        first_reaction_ms = 0.0

    step_ms = cfg.sample_step_ms
    metrics = RunMetrics(
        strategy=strategy,
        scenario=scenario.name,
        disagreement_ms=disagreement_samples * step_ms,
        disagreement_pct=(100.0 * disagreement_samples / valid_samples) if valid_samples else 0.0,
        dual_leader_ms=dual_leader_samples * step_ms,
        zero_leader_ms=zero_leader_samples * step_ms,
        total_switches=total_switches,
        post_event_switches=post_event_switches,
        transition_duration_ms=transition_ms,
        first_reaction_ms=first_reaction_ms,
    )
    return metrics, trace


# ============================================================================
# Visualização (tabela CLI + gráfico matplotlib opcional + exportação CSV)
# ============================================================================

def aggregate_metrics(runs: List[RunMetrics]) -> Dict[str, float]:
    return {
        "disagree_ms": statistics.mean(r.disagreement_ms for r in runs),
        "disagree_pct": statistics.mean(r.disagreement_pct for r in runs),
        "dual_ms": statistics.mean(r.dual_leader_ms for r in runs),
        "dual_max_ms": max(r.dual_leader_ms for r in runs),
        "zero_ms": statistics.mean(r.zero_leader_ms for r in runs),
        "switches": statistics.mean(r.total_switches for r in runs),
        "trans_ms": statistics.mean(r.transition_duration_ms for r in runs),
        "trans_max_ms": max(r.transition_duration_ms for r in runs),
        "react_ms": statistics.mean(r.first_reaction_ms for r in runs),
    }


def print_comparison_table(
    scenario: Scenario,
    results_by_strategy: Dict[str, List[RunMetrics]],
) -> None:
    print(f"\n=== Cenário: {scenario.name} — {scenario.description} ===")
    header = (
        f"{'Estratégia':<13} | {'Transição(ms)':>15} | {'Discord.(ms)':>12} | "
        f"{'SplitBrain(ms)':>14} | {'0-Líder(ms)':>11} | {'Trocas':>6}"
    )
    print(header)
    print("-" * len(header))
    for strat, runs in results_by_strategy.items():
        agg = aggregate_metrics(runs)
        trans_str = f"{agg['trans_ms']:6.1f} (max {agg['trans_max_ms']:5.0f})"
        dual_str = f"{agg['dual_ms']:5.1f} (max {agg['dual_max_ms']:4.0f})"
        print(
            f"{strat:<13} | {trans_str:>15} | {agg['disagree_ms']:12.1f} | "
            f"{dual_str:>14} | {agg['zero_ms']:11.1f} | {agg['switches']:6.1f}"
        )


def plot_traces(scenario: Scenario, traces: Dict[str, RunTrace]) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("\n[AVISO] matplotlib não está instalado neste Python; use --csv ou execute no ambiente com matplotlib (ex: o mesmo do log_viewer.py).")
        return

    strategies = list(traces.keys())
    fig, axs = plt.subplots(len(strategies) + 1, 1, figsize=(13, 3.0 * (len(strategies) + 1)), sharex=True)

    # Painel superior: scores das 3 controladoras
    ref_trace = traces[strategies[0]]
    colors = ["tab:red", "tab:green", "tab:purple"]
    for nid, sc in ref_trace.scores.items():
        axs[0].plot(ref_trace.times_s, sc, color=colors[nid % len(colors)], alpha=0.8, label=f"PX4 {nid} score")
    if scenario.event_time_s > 0:
        axs[0].axvline(scenario.event_time_s, color="black", linestyle="--", alpha=0.6, label="Evento")
    axs[0].set_title(f"Cenário: {scenario.name} — {scenario.description}")
    axs[0].set_ylabel("EKF Score")
    axs[0].grid(True)
    axs[0].legend(loc="upper right")

    for row, strat in enumerate(strategies, start=1):
        ax = axs[row]
        tr = traces[strat]
        for nid, l_series in tr.leaders.items():
            offset = nid * 0.08
            ax.step(
                tr.times_s,
                [v + offset for v in l_series],
                where="post",
                linewidth=1.8,
                color=colors[nid % len(colors)],
                label=f"PX4 {nid}",
            )

        # Destaca divergência (laranja) e split-brain / >=2 atuando nos ESCs (vermelho)
        def shade_spans(mask: List[bool], color: str, alpha: float, label: str) -> None:
            inside = False
            start = 0.0
            labeled = False
            for idx, flag in enumerate(mask):
                if flag and not inside:
                    inside = True
                    start = tr.times_s[idx]
                elif not flag and inside:
                    ax.axvspan(start, tr.times_s[idx], color=color, alpha=alpha, label=None if labeled else label)
                    labeled = True
                    inside = False
            if inside:
                ax.axvspan(start, tr.times_s[-1], color=color, alpha=alpha, label=None if labeled else label)

        shade_spans(tr.disagreement, "orange", 0.22, "Discordância")
        shade_spans(tr.dual_leader, "red", 0.35, "Split-Brain (>=2 nos ESCs)")

        ax.set_ylabel(f"{strat}\nLeader ID")
        ax.set_yticks([-1, 0, 1, 2])
        ax.grid(True)
        ax.legend(loc="upper right", ncol=5, fontsize=8)

    axs[-1].set_xlabel("Tempo (s)")
    plt.tight_layout()
    plt.show()


def export_html(path: str, panels: List[Tuple[Scenario, Dict[str, RunTrace]]]) -> None:
    """Gera relatório HTML/SVG autocontido (sem dependências externas)."""
    colors = ["#d62728", "#2ca02c", "#9467bd"]
    parts: List[str] = [
        "<!DOCTYPE html><html><head><meta charset='utf-8'>",
        "<title>GD350 TMR Consensus Simulation</title>",
        "<style>body{font-family:Segoe UI,Arial,sans-serif;margin:24px;background:#fafafa;color:#222}"
        "h1{margin-bottom:4px}h2{margin-top:28px;border-bottom:1px solid #ddd;padding-bottom:4px}"
        ".card{background:#fff;border:1px solid #e0e0e0;border-radius:8px;padding:14px;margin:12px 0}"
        "svg{width:100%;height:auto;display:block}.legend{font-size:12px;color:#555;margin-top:6px}"
        "</style></head><body><h1>GD350 — Simulação de Consenso TMR</h1>",
    ]

    w, h = 1000, 150
    ml, mr, mt, mb = 55, 16, 18, 24
    pw, ph = w - ml - mr, h - mt - mb

    for sc, traces in panels:
        parts.append(f"<div class='card'><h2>{sc.name} — {sc.description}</h2>")
        ref = next(iter(traces.values()))
        t_max = max(ref.times_s) if ref.times_s else 1.0

        def sx(t: float) -> float:
            return ml + (t / t_max) * pw

        # 1) Gráfico de Scores
        vals = [v for sc_list in ref.scores.values() for v in sc_list if math.isfinite(v)]
        y_min = 0.0
        y_max = max(vals) * 1.1 if vals else 1.0

        def sy_score(v: float) -> float:
            return mt + ph - ((v - y_min) / max(1e-6, y_max - y_min)) * ph

        svg = [f"<svg viewBox='0 0 {w} {h}'>",
               f"<rect x='{ml}' y='{mt}' width='{pw}' height='{ph}' fill='#fcfcfc' stroke='#ddd'/>",
               f"<text x='{ml}' y='13' font-size='11' font-weight='bold'>EKF Scores (raw)</text>"]
        if sc.event_time_s > 0:
            ex = sx(sc.event_time_s)
            svg.append(f"<line x1='{ex:.1f}' y1='{mt}' x2='{ex:.1f}' y2='{mt+ph}' stroke='#333' stroke-dasharray='4,3'/>")
        for nid, sc_list in ref.scores.items():
            pts = [
                f"{sx(t):.1f},{sy_score(v):.1f}"
                for t, v in zip(ref.times_s[::3], sc_list[::3])
                if math.isfinite(v)
            ]
            if pts:
                svg.append(f"<polyline fill='none' stroke='{colors[nid % 3]}' stroke-width='1.5' points='{' '.join(pts)}'/>")
        svg.append(f"<text x='{ml-6}' y='{mt+10}' font-size='10' text-anchor='end'>{y_max:.2f}</text>")
        svg.append(f"<text x='{ml-6}' y='{mt+ph}' font-size='10' text-anchor='end'>0.00</text>")
        svg.append("</svg>")
        parts.append("".join(svg))

        # 2) Um painel por estratégia
        for strat, tr in traces.items():
            def sy_id(v: float) -> float:
                return mt + ph - ((v + 1.2) / 3.6) * ph

            svg = [f"<svg viewBox='0 0 {w} {h}'>",
                   f"<rect x='{ml}' y='{mt}' width='{pw}' height='{ph}' fill='#fcfcfc' stroke='#ddd'/>",
                   f"<text x='{ml}' y='13' font-size='11' font-weight='bold'>Estratégia: {strat}</text>"]

            for yv in (-1, 0, 1, 2):
                yy = sy_id(yv)
                svg.append(f"<line x1='{ml}' y1='{yy:.1f}' x2='{ml+pw}' y2='{yy:.1f}' stroke='#eee'/>")
                svg.append(f"<text x='{ml-6}' y='{yy+3:.1f}' font-size='10' text-anchor='end'>{yv}</text>")

            # Faixas de discordância (laranja) e split-brain (vermelho)
            for mask, col, op in [(tr.disagreement, "#ff9800", 0.22), (tr.dual_leader, "#e53935", 0.35)]:
                inside = False
                st = 0.0
                for idx, flag in enumerate(mask):
                    if flag and not inside:
                        inside = True
                        st = tr.times_s[idx]
                    elif not flag and inside:
                        x1, x2 = sx(st), sx(tr.times_s[idx])
                        svg.append(f"<rect x='{x1:.1f}' y='{mt}' width='{max(1.0, x2-x1):.1f}' height='{ph}' fill='{col}' opacity='{op}'/>")
                        inside = False
                if inside:
                    x1, x2 = sx(st), sx(tr.times_s[-1])
                    svg.append(f"<rect x='{x1:.1f}' y='{mt}' width='{max(1.0, x2-x1):.1f}' height='{ph}' fill='{col}' opacity='{op}'/>")

            for nid, l_series in tr.leaders.items():
                off = nid * 0.09
                pts = [f"{sx(t):.1f},{sy_id(v + off):.1f}" for t, v in zip(tr.times_s[::2], l_series[::2])]
                svg.append(f"<polyline fill='none' stroke='{colors[nid % 3]}' stroke-width='1.7' points='{' '.join(pts)}'/>")

            svg.append(f"<text x='{ml+pw}' y='{h-5}' font-size='10' text-anchor='end'>{t_max:.1f} s</text>")
            svg.append("</svg>")
            parts.append("".join(svg))

        parts.append("<div class='legend'>Cores: <b style='color:#d62728'>PX4 0</b>, <b style='color:#2ca02c'>PX4 1</b>, <b style='color:#9467bd'>PX4 2</b> | Faixa laranja: discordância | Faixa vermelha: Split-Brain (&ge;2 atuando nos ESCs)</div></div>")

    parts.append("</body></html>")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(parts))
    print(f"Relatório HTML/SVG salvo em: {path}")


def export_csv(path: str, all_rows: List[RunMetrics]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "scenario", "strategy", "transition_duration_ms", "first_reaction_ms",
            "disagreement_ms", "disagreement_pct", "dual_leader_ms",
            "zero_leader_ms", "total_switches", "post_event_switches",
        ])
        for r in all_rows:
            writer.writerow([
                r.scenario, r.strategy, f"{r.transition_duration_ms:.2f}",
                f"{r.first_reaction_ms:.2f}", f"{r.disagreement_ms:.2f}",
                f"{r.disagreement_pct:.2f}", f"{r.dual_leader_ms:.2f}",
                f"{r.zero_leader_ms:.2f}", r.total_switches, r.post_event_switches,
            ])
    print(f"\nResultados exportados para: {path}")


# ============================================================================
# CLI
# ============================================================================

def main() -> None:
    parser = argparse.ArgumentParser(description="Simulador de consenso TMR (GD350 PX4)")
    parser.add_argument(
        "--scenario",
        default="all",
        help="Cenário: all, crossing, fault, crash, close, bounce",
    )
    parser.add_argument("--ulog", default=None, help="Opcional: simular sobre um arquivo .ulg real")
    parser.add_argument("--runs", type=int, default=20, help="Número de rodadas Monte Carlo por cenário (default: 20)")
    parser.add_argument("--seed", type=int, default=42, help="Semente inicial (default: 42)")
    parser.add_argument("--period-ms", type=float, default=20.0, help="Período do loop em ms (default: 20)")
    parser.add_argument("--loss", type=float, default=0.01, help="Taxa de perda de pacote UDP 0..1 (default: 0.01)")
    parser.add_argument("--timeout-ms", type=float, default=100.0, help="Timeout de peer em ms (default: 100)")
    parser.add_argument("--hysteresis", type=float, default=0.08, help="Margem de histerese (default: 0.08)")
    parser.add_argument("--holdoff-ms", type=float, default=250.0, help="Holdoff pós-eleição em ms (default: 250)")
    parser.add_argument("--plot", action="store_true", help="Plota gráficos comparativos (requer matplotlib)")
    parser.add_argument("--html", default=None, help="Gera relatório visual HTML/SVG autocontido (sem matplotlib)")
    parser.add_argument("--csv", default=None, help="Salva todas as métricas detalhadas em CSV")
    args = parser.parse_args()

    cfg = SimConfig(
        loop_period_ms=args.period_ms,
        packet_loss=args.loss,
        peer_timeout_ms=args.timeout_ms,
        hysteresis_margin=args.hysteresis,
        holdoff_ms=args.holdoff_ms,
    )

    strategies = ["current", "global_hyst", "quorum_tmr"]

    if args.ulog:
        selected_scenarios = [make_ulog_scenario(args.ulog)]
    else:
        all_scenarios = make_scenarios()
        if args.scenario == "all":
            selected_scenarios = list(all_scenarios.values())
        elif args.scenario in all_scenarios:
            selected_scenarios = [all_scenarios[args.scenario]]
        else:
            raise SystemExit(f"Cenário inválido '{args.scenario}'. Opções: all, {', '.join(all_scenarios.keys())}")

    print(
        f"Configuração: loop={cfg.loop_period_ms}ms | jitter=±{cfg.loop_jitter_ms}ms | "
        f"rede={cfg.net_delay_min_ms}-{cfg.net_delay_max_ms}ms | perda={cfg.packet_loss*100:.1f}% | "
        f"timeout={cfg.peer_timeout_ms}ms | histerese={cfg.hysteresis_margin} | "
        f"holdoff={cfg.holdoff_ms}ms | runs={args.runs}"
    )

    all_rows: List[RunMetrics] = []
    html_panels: List[Tuple[Scenario, Dict[str, RunTrace]]] = []

    for sc in selected_scenarios:
        results_by_strategy: Dict[str, List[RunMetrics]] = {s: [] for s in strategies}
        sample_traces: Dict[str, RunTrace] = {}

        for strat in strategies:
            for r in range(args.runs):
                metrics, trace = run_simulation(
                    sc,
                    strat,
                    cfg,
                    seed=args.seed + r,
                    record_trace=((args.plot or bool(args.html)) and r == 0),
                )
                results_by_strategy[strat].append(metrics)
                all_rows.append(metrics)
                if trace is not None:
                    sample_traces[strat] = trace

        print_comparison_table(sc, results_by_strategy)

        if args.html and sample_traces:
            html_panels.append((sc, sample_traces))

        if args.plot and sample_traces:
            plot_traces(sc, sample_traces)

    if args.html and html_panels:
        export_html(args.html, html_panels)

    if args.csv:
        export_csv(args.csv, all_rows)


if __name__ == "__main__":
    main()
