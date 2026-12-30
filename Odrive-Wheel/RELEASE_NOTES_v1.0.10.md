# ODrive Wheel Forge v1.0.10

## Português

> [!WARNING]
> **Segurança ao atualizar via DFU:** desligue a fonte de potência (24 V / 36 V) antes de entrar em modo DFU e gravar o firmware. Após o boot, confira a tensão VBUS lida e ajuste `dc_bus_overvoltage_ramp_start` pelo menos **+2,5 V acima** da tensão real da fonte (ex.: `38.5 / 41.0 / 43.0 V` para fonte de 36 V).

### Proteção Térmica do Resistor de Freio e Blindagem de Rampa VBUS (P0)

- **Guarda térmica no ISR de 8 kHz (`BrakeThermalGuard`):** monitora continuamente o duty cycle do resistor de freio em `update_brake_current()`:
  - Com o motor em **IDLE**, qualquer disparo contínuo da rampa de sobretensão (`> 5%`) por **0,5 s** desarma imediatamente com `ERROR_DC_BUS_OVER_VOLTAGE`, impedindo superaquecimento silencioso ao trocar o divisor VBUS ou atualizar firmware.
  - Com o motor **armado**, um integrador de energia térmica (`1,5 duty·s` acima de 25% de duty) desarma em ~2,1 s a 95% de duty (~3,3 s a 70%), preservando totalmente picos legítimos de frenagem FFB (ex.: 300 ms a 95%).
- **Validação em runtime via ASCII:** tentativas de gravar `dc_bus_overvoltage_ramp_start` ou `ramp_end <= vbus_voltage + 0,5 V`, ou de ativar `enable_dc_bus_overvoltage_ramp` com `ramp_start` abaixo do barramento atual, são rejeitadas com `invalid value`.
- **Proteção no boot e na troca de `sys.vbusdiv`:**
  - `ADR_VBUS_DIVIDER` agora é preservado durante migrações de `EE_LAYOUT_VERSION` antes de formatar a EEPROM emulada.
  - Ao alterar `sys.vbusdiv` em runtime, o firmware calcula o VBUS previsto e desativa automaticamente a rampa de freio em RAM se `ramp_start` ficar `<= VBUS_previsto + 0,5 V`.
  - Na inicialização, se `vbusdiv` tiver sido resetado para o padrão ou se `ramp_start <= vbus_voltage + 0,5 V`, a rampa obsoleta é desativada automaticamente em RAM.

### Salvamento em Flash sem Reboot e Correções de Persistência

- **Novo comando `sys.savenvm!` (save sem reboot):** salva a configuração ODrive (setores S10/S11) sem chamar `NVIC_SystemReset()`. Exige motores em IDLE, coloca o PWM do resistor em estado seguro durante o stall da Flash, ressincroniza `TIM8`/`ControlLoop_IRQn`/ADCs via `board_resync_timers_after_flash()`, rearma o resistor e atualiza os ganhos de corrente e PLL do encoder ao retornar.
- **Recuperação de falha na NVM (`ConfigManager::prepare_store()`):** limpa automaticamente o estado `kStoreStateFailed` antes de tentar nova gravação.
- **Detecção real de erros em `sys.save!`:** `EffectsCalculator::saveFlash()` contabiliza falhas de `Flash_Write()` em `s_last_save_errors`, e `sys.save!` / `sys.savenvm!` retornam `ERR:armed` quando o motor está armado.

### Validação

- 106/106 testes de contrato e regressão passaram (`python -m unittest Odrive-Wheel/tests/test_firmware_safety_contract.py`).
- Build ARM para STM32F405 concluído com 0 erros (`text = 290.716 B`, `data = 1.752 B`, `bss = 144.968 B`); artefatos `.bin`, `.elf` e `.hex` anexados.

## English

> [!WARNING]
> **DFU Flashing Safety:** disconnect/power off the main DC power supply (24 V / 36 V) before entering DFU mode and flashing firmware. After booting, verify the live VBUS reading and keep `dc_bus_overvoltage_ramp_start` at least **+2.5 V above** the measured PSU voltage (e.g., `38.5 / 41.0 / 43.0 V` for a 36 V PSU).

### Brake Resistor Thermal Guard & VBUS Ramp Protection (P0)

- **8 kHz ISR thermal guard (`BrakeThermalGuard`):** continuously monitors brake resistor duty cycle inside `update_brake_current()`:
  - While **IDLE**, any sustained overvoltage ramp duty (`> 5%`) for **0.5 s** immediately trips `ERROR_DC_BUS_OVER_VOLTAGE`, preventing silent brake resistor overheating after a VBUS divider change or firmware update.
  - While **armed**, a thermal duty-seconds integrator (`1.5 duty·s` above 25% duty) trips in ~2.1 s at 95% duty (~3.3 s at 70%), while tolerating legitimate transient FFB regen spikes (e.g., 300 ms at 95%).
- **ASCII write validation:** rejects setting `dc_bus_overvoltage_ramp_start` or `ramp_end <= vbus_voltage + 0.5 V`, or enabling `enable_dc_bus_overvoltage_ramp` when `ramp_start` is at or below live VBUS.
- **Boot & runtime `sys.vbusdiv` guards:**
  - `ADR_VBUS_DIVIDER` is preserved across `EE_LAYOUT_VERSION` migrations before `EE_Format()`.
  - Changing `sys.vbusdiv` live checks predicted VBUS and disarms the overvoltage ramp in RAM if `ramp_start <= predicted_vbus + 0.5 V`.
  - On boot, stale `enable_dc_bus_overvoltage_ramp` is automatically disabled in RAM if `vbusdiv` fell back to default or `ramp_start <= vbus_voltage + 0.5 V`.

### No-Reboot NVM Save & Persistence Fixes

- **New `sys.savenvm!` command (no-reboot Flash save):** persists ODrive NVM (S10/S11) without `NVIC_SystemReset()`. Requires all axes IDLE, floats brake PWM across the Flash stall, resynchronizes `TIM8`/`ControlLoop_IRQn`/ADCs via `board_resync_timers_after_flash()`, re-arms the brake resistor, and refreshes motor/encoder gains.
- **NVM store recovery:** `ConfigManager::prepare_store()` cleanly recovers from `kStoreStateFailed`.
- **Accurate Flash error reporting:** `EffectsCalculator::saveFlash()` accumulates `Flash_Write()` failures into `s_last_save_errors`, and `sys.save!` / `sys.savenvm!` return `ERR:armed` when armed.

### Validation

- 106/106 contract and regression tests passed (`python -m unittest Odrive-Wheel/tests/test_firmware_safety_contract.py`).
- STM32F405 ARM build succeeded with 0 errors (`text = 290,716 B`, `data = 1,752 B`, `bss = 144,968 B`); `.bin`, `.elf`, and `.hex` artifacts attached.
