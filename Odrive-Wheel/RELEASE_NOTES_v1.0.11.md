# ODrive Wheel Forge v1.0.11

## Português

### Confiabilidade de Entrada em DFU (USB WebUSB / Windows)

- **Desconexão limpa do USB antes do reset para DFU (`ODrive::enter_dfu_mode()`):** desarma o resistor de freio, aplica soft-disconnect explícito (`USB_OTG_DCTL_SDIS`) e desliga o PHY (`USB_OTG_GCCFG_PWRDWN`) antes do `NVIC_SystemReset()`.
- **Pausa de estabilização no barramento USB (`early_start_checks()`):** mantém a linha `D+` desconectada por ~500–800 ms em HSI 16 MHz antes de iniciar o bootloader ROM (`0x1FFF0000`), garantindo que Windows PnP, hubs USB e o `UsbServiceWin` do Chrome/Edge concluam o encerramento do dispositivo `1209:0D40` (`COM`) antes da chegada do `STM32 Bootloader` (`0483:DF11`).
- **Salto padrão ST AN2606 para a ROM DFU:** ativa `SYSCFG`, remapeia System Memory em `0x00000000` (`SYSCFG->MEMRMP = 0x01`), zera `SCB->VTOR` e carrega atomicamente o `MSP` e o reset vector da ROM (`0x1FFF0000`/`0x1FFF0004`).

### Validação

- 107/107 testes de contrato e regressão passaram (`python -m unittest Odrive-Wheel/tests/test_firmware_safety_contract.py`).
- Build ARM para STM32F405 concluído com 0 erros (`text = 290.864 B`, `data = 1.752 B`, `bss = 144.968 B`); artefatos `.bin`, `.elf` e `.hex` anexados.

## English

### Reliable DFU Entry (WebUSB / Windows)

- **Clean USB soft-disconnect before DFU reset (`ODrive::enter_dfu_mode()`):** disarms the brake resistor, asserts `USB_OTG_DCTL_SDIS`, and powers down the USB PHY (`USB_OTG_GCCFG_PWRDWN`) prior to `NVIC_SystemReset()`.
- **USB bus detach settle window (`early_start_checks()`):** keeps `D+` detached for ~500–800 ms on 16 MHz HSI before jumping to the STM32 ROM bootloader (`0x1FFF0000`), allowing Windows PnP, USB hubs, and Chromium's `UsbServiceWin` to finish tearing down the `1209:0D40` composite device before `0483:DF11` enumerates.
- **ST AN2606 compliant ROM jump:** enables `SYSCFG`, remaps System Memory to `0x00000000` (`SYSCFG->MEMRMP = 0x01`), clears `SCB->VTOR`, and atomically loads the ROM `MSP` and entry point (`0x1FFF0000`/`0x1FFF0004`).

### Validation

- 107/107 contract and regression tests passed (`python -m unittest Odrive-Wheel/tests/test_firmware_safety_contract.py`).
- STM32F405 ARM build succeeded with 0 errors (`text = 290,864 B`, `data = 1,752 B`, `bss = 144,968 B`); `.bin`, `.elf`, and `.hex` artifacts attached.
