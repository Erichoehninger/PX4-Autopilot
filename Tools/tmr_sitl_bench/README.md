# GD350 — Bancada Real de Simulação 3× Pixhawk em Ethernet Virtual

Ferramenta de validação **100% real** que executa **3 instâncias completas do firmware PX4 (`GD_sitl_default/bin/px4`)** — rodando exatamente o mesmo código C++ de `sensor_can_publisher.cpp`, `ControlAllocator.cpp`, `EKF2.cpp`, `uORB` e `logger` — conectadas por um **switch Ethernet virtual Linux (`br-tmr`)** com controle real de latência, jitter, perda de pacotes (`tc netem`) e desconexão física de cabo.

## Topologia emulada

```
  Switch Ethernet Virtual: br-tmr (192.168.0.1/24 + sniffer UDP passivo :14560)
    ├── veth-tmr0 [tc netem] <-> eth0 @ px4_ns0 (192.168.0.10/24) -> PX4 #0 (ID=0)
    ├── veth-tmr1 [tc netem] <-> eth0 @ px4_ns1 (192.168.0.11/24) -> PX4 #1 (ID=1)
    └── veth-tmr2 [tc netem] <-> eth0 @ px4_ns2 (192.168.0.12/24) -> PX4 #2 (ID=2)
```

Cada Pixhawk roda o simulador interno de física 6-DOF + sensores (`10040_sihsim_quadx`: IMU, GPS, Barômetro, Magnetômetro, EKF2, controladores MC, `ControlAllocator`, `logger`) sem necessidade de Gazebo, com broadcast UDP real em `192.168.0.255:14560`.

## Como executar (no Windows PowerShell)

### 1. Suíte completa de testes automatizados
```powershell
.\run_tmr_bench.ps1 --test all
```

### 2. Testes específicos
```powershell
.\run_tmr_bench.ps1 --test steady,cable_cut,kill_leader,gps_fault,net_stress,double_fail
```

### 3. Recompilar o `GD_sitl_default` após alterar o código C++ e testar
```powershell
.\run_tmr_bench.ps1 --build --test all
```

### 4. Simular switch com latência/jitter/perda base
```powershell
.\run_tmr_bench.ps1 --delay-ms 3 --jitter-ms 1.5 --loss-pct 2 --test all
```

### 5. Interface Gráfica 3D Wireframe + Modo Interativo ao Vivo
No terminal **WSL (bash)**:
```bash
# Modo interativo (sobe a UI Web 3D em http://localhost:8765 + prompt tmr-bench> no terminal):
sudo python3 tools/tmr_sitl_bench/tmr_bench.py --interactive

# Apenas Interface Web 3D (sem prompt bloqueante no terminal; encerre pelo botão ou Ctrl+C):
sudo python3 tools/tmr_sitl_bench/tmr_bench.py --ui
```
Depois abra **`http://localhost:8765`** no navegador do Windows (Chrome/Edge). Você verá:
- **Aeronave Wireframe 3D interativa** (arraste para girar, scroll para zoom, atitude ao vivo vinda do quatérnio da líder), com as 3 Pixhawks diferenciadas por cor (**PX4 #0 Vermelho**, **PX4 #1 Verde**, **PX4 #2 Roxo**), **destaque dourado pulsante na líder ativa** e pulsos animados de comando saindo da líder para os 4 motores/ESCs.
- **Botões ao vivo por controladora**: *Cortar/Reconectar Cabo*, *Kill (Energia)/Reboot*, *Falha GPS+Baro*, *NSH Status*, além de controles `tc netem`, console NSH direto e gráficos em tempo real (EKF Score e Líder Confirmado).

Comandos opcionais no prompt `tmr-bench>`:
- `live` — estado ao vivo no fio Ethernet (`filt`, `raw`, `vote`, `conf`, `epoch`, `LPI_last`)
- `0: sensor_can_publisher status` — envia qualquer comando NSH para a PX4 `0`, `1` ou `2`
- `cut 0` / `replug 0` — desconecta / reconecta o cabo Ethernet da PX4 `#0`
- `netem 1 15 5 10` — aplica `15ms ± 5ms` e `10%` de perda no cabo da PX4 `#1`
- `kill 0` / `reboot 0` — simula queda súbita de energia (`SIGKILL`) e reboot da PX4 `#0`
- `fault 0 gps off` / `fault 0 gps ok` — injeta/remove falha real de sensor no PX4 `#0`
- `quit` — encerra com limpeza do switch virtual e salva o relatório completo

## Testes automatizados incluídos

| Teste | O que valida |
|---|---|
| `steady` | Estabilidade em regime permanente, taxa Hz por nó, discordância, split-brain (voto e LPI no fio) e confirmação de `actuate=YES` em apenas 1 Pixhawk |
| `cable_cut` | Desconexão física do cabo Ethernet do líder (`veth DOWN`), tempo de failover e transição, e reconexão limpa (`veth UP`) sem split-brain |
| `kill_leader` | Queda súbita de energia (`SIGKILL`) no líder, failover 3→2 e reboot completo com reintegração 2→3 |
| `gps_fault` | Injeção real de falha `failure gps off` + `failure baro off` no líder para degradar o EKF2 real |
| `net_stress` | Estresse de rede via `tc netem` (`8ms ± 4ms, 5% loss` em todos + `30% loss` no líder) |
| `double_fail` | Falha dupla em cascata (3→2→1 nó sobrevivente com `quorum=1`) seguida de recuperação (1→3) |

## Artefatos gerados em `tmr_bench_runs/<timestamp>/`

- **`report.html`**: relatório visual autocontido (abra no navegador) com tabela PASS/FAIL e gráficos sincronizados de EKF Score, Líder Confirmado e pacotes `ETH_MSG_LEADER_INFO` capturados no fio.
- **`wire_capture.csv`**: todos os pacotes UDP decodificados em resolução de microssegundos.
- **`px4_0.log`, `px4_1.log`, `px4_2.log`**: logs completos de console das 3 controladoras.
- **`ulogs/*.ulg`**: logs `.ulg` reais gerados pelo `logger` do PX4 (compatíveis com `log_viewer.py` e Flight Review).
