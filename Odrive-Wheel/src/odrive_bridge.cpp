// Phase 2c — Bridge FFB ⇄ ODrive v0.5.6 stock.
// Este é o UNICO arquivo que inclui odrive_main.h fora da árvore ODrive — evita
// colisão entre nomes "Axis" (ODrive) e "Axis" (OpenFFBoard FFB stack).

#include "odrive_bridge.h"
#include "odrive_main.h"

extern "C" float low_level_ffb_get_vbus_snapshot(void);
extern "C" float low_level_ffb_get_ibus_snapshot(void);
extern "C" float low_level_ffb_get_brake_current_snapshot(void);

extern "C" void odrive_bridge_init(void) {
    // v0.5.6 stock: motor.setup() + axis.start_thread() já correm pelo
    // odrive_main() normal. TIM3 encoder quadrature está ativo. Nada a fazer.
}

// ===================== Option A — thread de leitura do encoder ===============
// Objetivo: tirar a leitura SPI do MT6835 do ISR prio-0 (sampling_cb) pra uma
// thread dedicada, eliminando a fome de USB/FFB.
//
// Sincronização: em vez de busy-wait no DWT (que queimava todo o CPU idle em
// osThreadYield e deixava a amostra com idade aleatória de 0-125 µs), a thread
// bloqueia num semáforo binário liberado pelo control loop (8 kHz, IRQ de
// baixa prioridade — CMSIS permitido lá, ao contrário do sampling_cb prio-0).
// Encoder::update() consome pos_abs_ e dá o kick; a thread lê logo depois que
// a IRQ sai. A amostra consumida no ciclo N foi lida logo após o ciclo N-1 →
// atraso de ~1 período CONSTANTE (puro delay, fácil pra PLL) em vez de jitter.
// Se a thread atrasar, os kicks saturam em 1 (semáforo binário) e leituras são
// puladas — inofensivo, a PLL interpola.
static osSemaphoreId enc_spi_sem = nullptr;

static void enc_spi_thread(void* arg) {
    (void)arg;
    Encoder& e = axes[0].encoder_;

    for (;;) {
        // Timeout de 100 ms como guarda: se o control loop parar de kickar
        // (motor thread travada?), a thread não fica presa pra sempre.
        if (osSemaphoreWait(enc_spi_sem, 100) != osOK)
            continue;
        // Pausa pós Program-EEPROM: datasheet 7.6.6 proíbe QUALQUER operação
        // SPI por >= 6 s após o comando. sys.mteeprom! arma este estado.
        if (e.mt6835_spi_paused_.load(std::memory_order_acquire)) {
            if ((int32_t)(osKernelSysTick() - e.mt6835_spi_pause_until_tick_) < 0)
                continue;
            e.mt6835_spi_paused_.store(false, std::memory_order_release);
        }
        if (e.mode_ == Encoder::MODE_SPI_ABS_MT6835) {
            e.abs_spi_start_transaction();      // polled read + abs_spi_cb → pos_abs_
        }
    }
}

// Chamado pelo Encoder::update() (contexto: control loop IRQ de baixa
// prioridade, 8 kHz) quando mode == MT6835. osSemaphoreRelease é ISR-safe
// (cmsis_os usa xSemaphoreGiveFromISR em handler mode).
extern "C" void odrive_bridge_enc_spi_kick(void) {
    if (enc_spi_sem)
        osSemaphoreRelease(enc_spi_sem);
}

extern "C" void odrive_bridge_start_enc_thread(void) {
    osSemaphoreDef(encSpiSem);
    enc_spi_sem = osSemaphoreCreate(osSemaphore(encSpiSem), 1);
    osSemaphoreWait(enc_spi_sem, 0);   // começa vazio; 1º kick vem do control loop

    // AboveNormal (USB/tusb é Normal): a leitura dura ~5-9 µs a cada 125 µs
    // (~6% CPU) — curta demais pra estrangular USB, e a prioridade garante que
    // ela rode logo após o kick em vez de esperar o round-robin do tick.
    osThreadDef(encSpiThread, enc_spi_thread, osPriorityAboveNormal, 0, 1024 / sizeof(StackType_t));
    osThreadCreate(osThread(encSpiThread), NULL);
}

extern "C" float odrive_bridge_get_pos_turns(void) {
    // Publicado pelo loop de controle do encoder para leitura sem corrida
    // entre o ISR de 8 kHz e a tarefa FFB de 1 kHz.
    return axes[0].encoder_.get_ffb_pos_turns_snapshot();
}

extern "C" void odrive_bridge_get_motion_snapshot(
    float* position_turns, float* velocity_turns_per_second) {
    if (position_turns == nullptr || velocity_turns_per_second == nullptr) return;
    axes[0].encoder_.get_ffb_motion_snapshot(*position_turns,
                                             *velocity_turns_per_second);
}

extern "C" void odrive_bridge_set_input_torque(float nm) {
    // Efetivo apenas se axis está em CLOSED_LOOP_CONTROL + control_mode=TORQUE
    // + input_mode=PASSTHROUGH. Fora desses estados, escrita é ignorada pelo
    // Controller::update(). Defaults bakados no firmware atendem (control_mode=1,
    // input_mode=1) mas state precisa ser setado via ASCII ou pela UI HTML.
    axes[0].controller_.set_input_torque(nm);
}

// Bus current/voltage readouts — usados pelo peak tracker do ffb_task.
// Centralizados aqui pra não precisar incluir odrive_main.h em outros .cpp
// (colide com class Axis do OpenFFBoard).
extern "C" float odrive_bridge_get_ibus(void)        { return low_level_ffb_get_ibus_snapshot(); }
extern "C" float odrive_bridge_get_vbus(void)        { return low_level_ffb_get_vbus_snapshot(); }
extern "C" float odrive_bridge_get_motor_ibus(void)  { return axes[0].motor_.get_ffb_i_bus_snapshot(); }
extern "C" int   odrive_bridge_motor_is_armed(void)  { return axes[0].motor_.is_armed_ ? 1 : 0; }

// Telemetria 1 kHz pro HID input report (axes não usados Y, Z, Dial).
// vel_estimate em turns/s (PLL filtrado), Iq_measured em Ampères,
// torque_output em Nm. Tudo em float, escala aplicada no caller pra int16.
// vel/Iq usam .present().value_or(0) porque são OutputPort<float> (podem
// não ter valor se ainda nem rodou um ciclo do controller — raro mas
// possível durante boot).
extern "C" float odrive_bridge_get_vel_estimate(void) {
    return axes[0].encoder_.get_ffb_vel_estimate_snapshot();
}
extern "C" float odrive_bridge_get_iq_measured(void) {
    return axes[0].motor_.current_control_.get_ffb_iq_measured_snapshot();
}
extern "C" float odrive_bridge_get_torque_output(void) {
    return axes[0].controller_.get_ffb_torque_output_snapshot();
}
extern "C" float odrive_bridge_get_brake_resistor_current(void) {
    return low_level_ffb_get_brake_current_snapshot();
}

extern "C" void odrive_bridge_guard_vbusdiv_change(float predicted_vbus) {
    if (!odrv.config_.enable_dc_bus_overvoltage_ramp) {
        return;
    }
    if (predicted_vbus >= odrv.config_.dc_bus_overvoltage_ramp_start - 0.25f) {
        odrv.config_.enable_dc_bus_overvoltage_ramp = false;
    }
}

extern "C" int odrive_bridge_save_nvm_no_reboot(void) {
    for (auto& axis : axes) {
        if (axis.motor_.is_armed_) {
            return -1;
        }
    }
    return odrv.save_configuration_no_reboot() ? 1 : 0;
}

extern "C" float odrive_bridge_get_fet_temp(void) {
    return axes[0].motor_.fet_thermistor_.temperature_;
}

extern "C" float odrive_bridge_get_motor_temp(void) {
    return axes[0].motor_.motor_thermistor_.temperature_;
}

// Snapshot dos contadores de SPI do encoder + último raw recebido.
extern "C" void odrive_bridge_enc_get_raw(struct encraw_snap_t *snap) {
    auto& e = axes[0].encoder_;
    snap->ok_count    = e.abs_spi_ok_count_;
    snap->fail_parity = e.abs_spi_fail_parity_;
    snap->fail_ef     = e.abs_spi_fail_ef_;
    snap->fail_xfer   = e.abs_spi_fail_xfer_;
    snap->last_rx     = e.abs_spi_last_rx_;
    snap->pos_abs     = e.pos_abs_;
}

extern "C" void odrive_bridge_enc_get_magnet(struct magnet_snap_t *snap) {
    auto& e = axes[0].encoder_;
    uint16_t raw       = e.diaagc_raw_;
    snap->raw          = raw;
    snap->update_count = e.diaagc_update_count_;
    snap->agc          = raw & 0xFF;
    snap->lf           = (raw >> 8) & 1;
    snap->cof          = (raw >> 9) & 1;
    snap->magh         = (raw >> 10) & 1;
    snap->magl         = (raw >> 11) & 1;
}

// Anticogging calibration trigger — equivalente a chamar a função RPC
// `start_anticogging_calibration()` via Fibre. Necessário porque o campo
// `axis0.controller.config.anticogging.calib_anticogging` é marcado como
// readonly bool no YAML do ODrive (Property<const bool> no autogen), o
// que faz `w` via ASCII responder "not implemented". O cmdparser
// OpenFFBoard expõe isto via `axis.anticogcal!`.
//
// Pré-requisito: motor já calibrado, encoder pronto, control_mode setado
// pra POSITION_CONTROL, axis em CLOSED_LOOP_CONTROL. start_anticogging
// força mode=POSITION durante o procedimento (controller.cpp:86,94).
extern "C" int odrive_bridge_start_anticogcal(void) {
    // Reflete o axis.error_ check feito em start_anticogging_calibration:
    // se há erros, a função simplesmente não inicia (axis_->error_ ==
    // ERROR_NONE é a guarda).
    if (axes[0].error_ != Axis::ERROR_NONE) return 0;
    axes[0].controller_.start_anticogging_calibration();
    return 1;
}

// ===================== MT6835 register access (cmd_table) ====================
// Wrappers C pros command handlers (sys.mtread/mtwrite/mtzero/mteeprom/
// mtstatus) — cmd_table.cpp não pode incluir odrive_main.h (colisão de Axis).
// Todos retornam erro se o encoder não está em MODE_SPI_ABS_MT6835 (261).

extern "C" int odrive_bridge_mt6835_read_reg(int addr) {
    if (addr < 0 || addr > 0xFFF) return -1;
    uint8_t val = 0;
    if (!axes[0].encoder_.mt6835_read_reg((uint16_t)addr, &val)) return -1;
    return (int)val;
}

extern "C" int odrive_bridge_mt6835_write_reg(int addr, int val) {
    if (addr < 0 || addr > 0xFFF || val < 0 || val > 0xFF) return 0;
    return axes[0].encoder_.mt6835_write_reg((uint16_t)addr, (uint8_t)val) ? 1 : 0;
}

// Auto-set zero: grava a posição atual em ZERO_POS (volátil). Recusa com motor
// armado — mudar o zero do encoder debaixo do FOC deslocaria a referência de
// comutação (phase_offset ficaria inválido).
extern "C" int odrive_bridge_mt6835_set_zero(void) {
    if (axes[0].motor_.is_armed_) return 0;
    return axes[0].encoder_.mt6835_auto_set_zero() ? 1 : 0;
}

// Program EEPROM: persiste TODO o register map (ZERO_POS, HYST, BW, ABZ...).
// Recusa com motor armado. Pausa as leituras de ângulo da thread por 6.5 s
// (datasheet 7.6.6: nenhuma operação SPI por >= 6 s) — pos_abs_ congela nesse
// intervalo, por isso a guarda de desarme é obrigatória, não cosmética.
extern "C" int odrive_bridge_mt6835_program_eeprom(void) {
    auto& e = axes[0].encoder_;
    if (axes[0].motor_.is_armed_) return 0;
    // Arma a pausa ANTES do comando: nenhuma leitura pode se intrometer
    // entre o comando e o fim da janela de programação.
    e.mt6835_spi_pause_until_tick_ = osKernelSysTick() + 6500;
    e.mt6835_spi_paused_.store(true, std::memory_order_release);
    // Deixa uma leitura em curso da thread terminar (transação ~5 µs; 2 ticks
    // de margem cobrem qualquer preempção).
    osDelay(2);
    if (!e.mt6835_program_eeprom()) {
        e.mt6835_spi_paused_.store(false, std::memory_order_release);  // comando falhou — despausa
        return 0;
    }
    return 1;
}

// Snapshot de diagnóstico pro sys.mtstatus?.
extern "C" void odrive_bridge_mt6835_get_status(struct mt6835_snap_t *snap) {
    auto& e = axes[0].encoder_;
    uint8_t st         = e.mt6835_status_;
    snap->is_mt6835    = (e.mode_ == Encoder::MODE_SPI_ABS_MT6835) ? 1 : 0;
    snap->boot_ok      = e.mt6835_boot_comm_ok_ ? 1 : 0;
    snap->hyst_zeroed  = e.mt6835_hyst_zeroed_ ? 1 : 0;
    snap->overspeed    = (st >> 0) & 1;
    snap->weak_field   = (st >> 1) & 1;
    snap->undervolt    = (st >> 2) & 1;
    // Status da User Auto-Calibration (datasheet 9.2): reg 0x113[7:6].
    // 0=sem cal, 1=rodando, 2=falhou, 3=sucesso. -1 = leitura SPI falhou.
    uint8_t cal_reg = 0;
    snap->cal_state = e.mt6835_read_reg(0x113, &cal_reg) ? ((cal_reg >> 6) & 0x3) : -1;
}
