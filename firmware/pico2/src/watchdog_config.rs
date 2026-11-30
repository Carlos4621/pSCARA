use rp235x_hal::{Watchdog, fugit::MicrosDurationU32, pac};

pub(crate) fn start_watchdog(watchdog: &mut Watchdog, psm: &pac::PSM, period_us: u32) {
    watchdog.start(MicrosDurationU32::from_ticks(period_us));

    // rp235x-hal 0.3 escribe una máscara de 17 bits. Usar los 25 bits de
    // PSM_WDSEL del RP2350 como en Pico SDK, excepto los dos osciladores.
    psm.wdsel()
        .write(|w| unsafe { w.bits(0x01ff_ffff).xosc().clear_bit().rosc().clear_bit() });

    // start() escribe CTRL con los bits de pausa en su valor de reset.
    // Limpiarlos después de arrancar conserva ENABLE y la cuenta en marcha.
    watchdog_registers().ctrl().modify(|_, w| {
        w.pause_dbg0()
            .clear_bit()
            .pause_dbg1()
            .clear_bit()
            .pause_jtag()
            .clear_bit()
    });
}

pub(crate) fn watchdog_registers() -> &'static pac::watchdog::RegisterBlock {
    // SAFETY: la única escritura directa de CTRL está en start_watchdog,
    // que tiene el préstamo exclusivo del watchdog. Los demás accesos son lecturas.
    unsafe { &*pac::WATCHDOG::ptr() }
}
