// SPDX-License-Identifier: MIT
//! Functions that can be called by themselves, in an emulator: that is how they
//! were compared with the vendor's. A list of their addresses in the ELF, not in
//! the image: without it the compiler, seeing all callers,
//! would inline a function away or change what it takes.

macro_rules! tested {
    ($($module:ident: $($name:ident),+;)+) => {
        #[repr(transparent)]
        struct Function(#[allow(dead_code)] *const ());
        unsafe impl Sync for Function {}
        $($(const _: () = {
            #[used]
            #[link_section = ".tested"]
            static REFERENCE: Function = Function(crate::$module::$name as *const ());
        };)+)+
    };
}

tested! {
    cca: beacon, init, set, step_back;
    efuse: extra_24, extra_5, flash_extra, flash_mac, flash_offsets_24, flash_offsets_5, flash_trim, last_word, mac, offset_24, offset_5, offsets_24, offsets_5, trim, trim_fine, word;
    gpio: init, lines_irq, mail_irq;
    hetb: answer, cancelled, choose, done, due, init, off, on, received, reset;
    hostmsg: ke_msg_send;
    kernel: msg_alloc, msg_send_basic, state_get, state_set;
    list: extract, init, insert_after, pop_front, push_back, push_front;
    machw: clock, defaults, disable_interrupts, force_idle, fsm_reset, gen_irq, idle_req, init, reset_evt, stop;
    mm: get_mac_addr, idle_evt, no_idle_start, no_idle_stop, set_coex, set_stack_start, set_tx_power;
    phy: clock_280, clock_320, dpd_coefficient, dpd_load, frame_power, get_channel, modem_start, own_frames_power, rf_irq, set_aid, set_channel, switch, table_close, table_load, table_open, tx_gain_load, tx_level;
    pmu: change, crystal, read, start, write;
    power: enter, leave;
    rfcal: dc_offsets, transmitter;
    rfcaltx: all, capacitor;
    rfstart: clock_duty, current_to_24, current_to_5, registers, supply_core, supply_rf, temperature;
    rxring: hwdesc_monitor;
    sdio: phase_set;
    stamgmt: key_group, key_pairwise;
    start: core_clock, cpu_clock, mailboxes, memory, platform;
    timer: set, start_clock;
    tx: power_changed;
    txagg: constraints;
    txctl: halt_ac, protect_long_ampdu, protect_long_frame;
    txframe: init_desc, push_int;
    txirq: multi_station;
    txreset: pause, reset;
    vectors: enable;
    vif: ap_mode_off, ap_mode_on;
}
