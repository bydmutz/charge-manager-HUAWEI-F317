# gestor-f317 — Battery charge manager for Spreadtrum feature phones

Reusable C charge manager extracted and hardware-validated on the
Huawei F317 / Entel (Spreadtrum SC6530C, Ni-MH 3×1.2 V pack), running
in the background: plug USB → charging starts automatically, the host
app keeps working (music, saving), and it stops by itself when full.

> ⚠️ **Bench-first.** This code drives real charge current. Validate
> the ON sequence and the cut against a dummy load / battery simulator
> and an independent current measurement on *your* board before
> connecting a real pack. Every unit needs its own calibration.

## What you get

| Layer | Files | Portability |
|---|---|---|
| Decision core (Huawei logic port) | `entel.c/.h`, `temperature.h` | Copy as-is if your ADC semantics match (voltage A0, temperature A1, current A4, guard A6) |
| Cycle supervisor | `manager.c/.h` | Copy as-is: BOOT→READY→ARMED→STARTING→RUNNING→VERIFY→OBSERVED, absolute lease expiry, 30 min residual-current verification |
| Session service | `session.c/.h`, `acquire.c`, `pack.c` | Copy as-is; connect via the callbacks below |
| Per-unit calibration | `factory.c/.h` | Copy, then add/verify your unit's NV records — never transplant another unit's calibration |
| Board services (F317 reference) | `board.c`, `inhibit.c`, `stop_regs.inc` | **Rewrite per model**: CHGR_CTRL0/1 addresses, GPIO banks/bits, ON sequence, current conversion |
| Examples | `examples/` | Screen UI + background autostart, standalone `main`, one-use NOR seal with manual rearm, portable low-battery logic |

## Behaviour (validated on hardware, Dec 2026)

- Plug USB → cycle starts automatically in background (edge-triggered,
  with automatic one-use-seal rearm when the pack measurement is in range).
- Music/app keeps running; saving a project during charge does not
  stop the cycle. Transient ADC glitches retry 3× before faulting.
- Termination: vendor DONE state (high voltage + plateau/−ΔV slope),
  plus heating (+8 °C), voltage drop ≥50 mV from peak, out-of-range
  (3000–4450 mV, 0–45 °C) and time caps. After the cut, residual
  current must read ~0 for 30 min to reach OBSERVED.
- One-use seal per cycle (NOR sector): if the device resets mid-cycle,
  the next start refuses (ERROR 3) until a verified manual rearm.
- Low-battery protection is host-side (`examples/low_battery_logic.h`):
  warn at 3400 mV, autosave prompt at 3200 mV (choose slot, timeout
  defaults to current slot), clean shutdown at 3100 mV — battery-only,
  filtered/persistent readings. The charge profile floor stays 3000 mV.

## Quick porting checklist

1. Dump your unit's NOR; extract both calibration records and verify
   the A0 points against the real pack voltage. Add that parameter
   set to `factory.c`.
2. Map the board: USB → regulator/switch → pack path, sense resistor
   in the pack branch (DM-317: `A`, 0.36 Ω; B/C carry no pack current),
   third-contact function, control GPIO nets.
3. Rewrite `board.c` (ON sequence + current readback) and validate
   with a RAM probe: BASE → ON → cut → POST, measuring the sense
   resistor drop in all three states.
4. Rewrite `inhibit.c`/`stop_regs.inc` with readback on every step.
5. Pick a reserved NOR sector for the seal; adjust `DM_SECTOR` /
   `DM_PROGRAM` in `examples/cycle_store.inc`.
6. Integrate: `dm_session_boot()` at entry, `dm_session_start()` only
   on explicit request (or USB edge for autostart),
   `dm_session_service()` every loop iteration.
7. PC-test the supervisor mocks first, then a full RAM cycle, only
   then install and supervise the first real charge.

Full contract and step-by-step guide: **[PORTING.md](PORTING.md)**.

## Host contract

The host must provide (`manager.h`, `session.h`):

```c
uint32_t sys_timer_ms(void);
bool dm_app_ready(void);
bool dm_app_external(void);
unsigned dm_app_adc(unsigned selector);
bool f317_inhibit(void);
bool f317_regulated_until(uint32_t deadline_ms);
bool f317_read_path(dm_path_sample *out);
bool f317_validated_profile(dm_profile *out);
bool f317_acquire_cycle(void);
bool f317_rearm_cycle(void);
bool f317_unit_table(uint16_t table[16]);
```

## Known limitations

- `PACK UA` uses a provisional factor (470 µA/A4-count on the DM-317,
  profile uncertainty 9 mA). Do the simultaneous A4↔sense-drop
  session on your hardware to turn it into a validated conversion.
- Savings during charge can fault the sampler (safe inhibit); replug
  to restart. Unattended multi-hour charges want the external
  correlation above first.

## License

MIT — see [LICENSE](LICENSE). Contributions welcome: board profiles,
calibrations for other units, and ports to other Spreadtrum models.

## Credits

Extracted by reverse-engineering the stock F317 firmware
(`charge_ets_nie_5v.c`) and validated on real hardware in the
[MUTZOUND DM-317](https://github.com/bydmutz) groovebox project.
