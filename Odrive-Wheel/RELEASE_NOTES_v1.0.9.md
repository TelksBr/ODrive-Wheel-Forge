# ODrive Wheel Forge v1.0.9

## Português

### Segurança e Correções Críticas de Force Feedback (P0)

- **Efeitos condicionais sem inversão/runaway:** `Spring`, `Damper`, `Friction` e `Inertia` agora projetam a direção usando $u_x^2 \ge 0$, impedindo amortecimento ou mola negativos quando o jogo envia direção Norte (`0°`) ou Oeste (`270°`).
- **Inversão de FFB e eixo corrigidas:** `axis.ffbinvert` agora inverte apenas forças direcionais (`Constant`, `Ramp` e periódicos), sem inverter efeitos condicionais passivos do jogo; `axis.invert` mantém `cpOffset` alinhado no `Spring`.
- **Failsafe USB em Suspend/Disconnect:** `tud_suspend_cb()` agora aciona `ffb_on_usb_unmount()` (essencial no MKS XDrive Mini com `NOVBUSSENS`) e suprime `idleSpring` enquanto desconectado ou suspenso.
- **Proteção real de falha SPI no MT6835:** leituras válidas de CRC são publicadas atomicamente para o ISR de 8 kHz, restaurando `ERROR_ABS_SPI_COM_FAIL` em caso de desconexão/falha do encoder, e removendo o risco de wrap de 24,8 dias na pausa de gravação EEPROM.
- **Blindagem dos filtros Biquad:** `q` limitado à faixa persistida (`1..127`), proteção contra `Fc >= 0.5` (`tan(π/2)`) com bypass consistente em `Constant`, `Friction`, `Damper` e `Inertia`, e cálculo em precisão simples (`powf`/`tanf`/`sqrtf`).
- **Proteção de escrita na Flash:** `sys.save!`, `sys.eetest!`, `sys.eedump?` e `sys.eeformat!` agora recusam execução enquanto o motor estiver armado, evitando stall de CPU com o inversor energizado.

### Latência USB, Concorrência, Persistência e Compatibilidade HID PID (P1)

- **Menor latência no USB HID OUT:** removido `osDelay(1)` artificial da `usb_tusb_task` (usando `tud_task_ext(1, false)`) e elevada prioridade para `osPriorityAboveNormal`.
- **Serialização de HID IN:** PID Status Reports agora são enfileirados atomicamente e enviados exclusivamente pelo `ffb_thread`, eliminando corrida no buffer HID IN e descartes silenciosos.
- **Persistência do Master Gain:** `ADR_FFB_MASTER_GAIN` (`0x04F0`) registrado em `VirtAddVarTab` para sobreviver a page-swaps da EEPROM emulada.
- **Ciclo de vida HID PID e Friction:** `SetEffect` atualiza o tipo antes de reconfigurar filtros; `PID Block Free` protegido contra double-free; `Stop All`/`Start Solo` limpam flags de delay/loop/pause; efeitos finitos expiram mesmo com atuadores desabilitados; `Friction` alimenta `0.0f` no Biquad na deadband e trata saturação assimétrica zero.
- **Conformidade USB/HID e diagnósticos:** Device Descriptor IAD corrigido para `TUSB_CLASS_MISC (0xEF)`, Physical Max corrigido no `Set Periodic Report`, fallback de `GET_REPORT` até `CFG_TUD_HID_EP_BUFSIZE`, taxas reais em `main.hidrate`/`main.cfrate` e proteção de limites/overflow em estatísticas e `dt`.

### Qualidade do FFB, Feeling e Pedais/Botões (P2)

- **Deadband contínua no FOC:** `current_control_deadband` agora aplica transição suave sem degrau descontínuo, mantendo silêncio em repouso e preservando micro-detalhes em torno de zero torque.
- **Prioridade do batente eletrônico (Endstop):** em overshoot, o torque do jogo na direção externa não anula o soft-lock e o batente mantém escala integral `maxTorque_Nm` independente de `fxRatio`.
- **Debounce GPIO e Biquad *bumpless*:** botões e `ZEROWHEEL` contam com debounce de 12 ms (evitando double-shift em paddle shifters); filtro de pedais faz pré-carga em regime permanente (`prime`) na 1ª amostra (evitando falso `amin=0` no autocal) e atualizações de coeficientes Biquad em runtime preservam estado interno sem estalos.
- **`axis.expo` isolado das molas e Square em float:** `axis.expo` molda apenas a saída HID de direção sem deformar o sentimento físico das molas; `Square` preserva precisão float de envelope com primeira metade positiva conforme DirectInput.

### Validação

- 102 testes de contrato/regressão passaram (`python3 -m unittest discover -s tests -v`).
- Build ARM para STM32F405 concluído com sucesso (0 erros, 0 warnings); artefatos `.bin`, `.elf` e `.hex` anexados.

## English

### Safety & Critical Force Feedback Fixes (P0)

- **Non-inverting conditional effects:** `Spring`, `Damper`, `Friction`, and `Inertia` now project direction with $u_x^2 \ge 0$, preventing negative damping or runaway spring when a game sends North (`0°`) or West (`270°`) directions.
- **Fixed FFB and axis inversion:** `axis.ffbinvert` now flips only directional effects (`Constant`, `Ramp`, periodic waveforms) without inverting passive game conditions; `axis.invert` keeps `cpOffset` aligned in game `Spring` effects.
- **USB Suspend/Disconnect failsafe:** `tud_suspend_cb()` now triggers `ffb_on_usb_unmount()` (critical on MKS XDrive Mini with `NOVBUSSENS`) and suppresses `idleSpring` while disconnected or suspended.
- **Restored MT6835 SPI fault detection:** valid CRC reads are published atomically to the 8 kHz ISR so `ERROR_ABS_SPI_COM_FAIL` triggers on encoder disconnect/CRC loss, and EEPROM pause avoids the 24.8-day tick wraparound.
- **Biquad filter hardening:** `q` clamped to persisted range (`1..127`), Nyquist/zero-Q guards (`Fc >= 0.5`) with consistent bypass across `Constant`, `Friction`, `Damper`, and `Inertia`, and single-precision FPU math (`powf`/`tanf`/`sqrtf`).
- **Flash write safety:** `sys.save!`, `sys.eetest!`, `sys.eedump?`, and `sys.eeformat!` refuse execution while the motor is armed, avoiding CPU flash stalls with an energized inverter.

### USB Latency, Concurrency, Persistence & HID PID Compatibility (P1)

- **Lower HID OUT latency:** removed the artificial `osDelay(1)` in `usb_tusb_task` (switched to `tud_task_ext(1, false)`) and raised priority to `osPriorityAboveNormal`.
- **Serialized HID IN ownership:** PID Status Reports are queued atomically and transmitted exclusively by `ffb_thread`, preventing concurrent `epin_buf` races and silent drops.
- **Master Gain persistence:** registered `ADR_FFB_MASTER_GAIN` (`0x04F0`) in `VirtAddVarTab` so it survives emulated EEPROM page swaps.
- **HID PID lifecycle & Friction fixes:** `SetEffect` updates `type` before reconfiguring filters; `PID Block Free` guards against double-free; `Stop All`/`Start Solo` clear delay/loop/pause state; finite effects expire even with actuators disabled; `Friction` feeds `0.0f` into its Biquad inside the deadband and handles asymmetric zero saturation.
- **USB/HID compliance & diagnostics:** fixed Device Descriptor IAD class (`TUSB_CLASS_MISC`), fixed `Set Periodic Report` Physical Maximum (`0x46`), expanded `GET_REPORT` zero fallback up to `CFG_TUD_HID_EP_BUFSIZE`, wired live rates to `main.hidrate`/`main.cfrate`, and fixed stats/bounds/`dt` caps.

### FFB Quality, Feel & Pedals/Buttons (P2)

- **Continuous FOC deadband:** `current_control_deadband` now uses a continuous soft deadzone without a hard step jump, preserving fine low-torque details while keeping idle noise silent.
- **Electronic endstop priority:** outward game FFB no longer cancels the soft-lock in overshoot, and endstop torque retains full `maxTorque_Nm` scale independent of `fxRatio`.
- **GPIO debounce & bumpless Biquad:** added 12 ms debounce for buttons and `ZEROWHEEL` (preventing double shifts on paddle shifters), steady-state `prime()` on first pedal filter sample (avoiding false `amin=0` in autocal), and bumpless runtime coefficient updates.
- **Isolated `axis.expo` & float Square wave:** `axis.expo` shapes only HID steering output without distorting physical spring feel; `Square` keeps float envelope precision with DirectInput positive-first-half polarity.

### Validation

- All 102 contract/regression tests passed (`python3 -m unittest discover -s tests -v`).
- STM32F405 ARM build completed cleanly (0 errors, 0 warnings); `.bin`, `.elf`, and `.hex` artifacts are attached.
