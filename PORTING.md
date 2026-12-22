# Gestor de carga reutilizable — portado a otro programa/teléfono

Paquete snapshot del gestor validado en hardware en el DM-317
(2026-12-22, incluye modo fondo automático v3/v4). El núcleo de
decisión/supervisión es independiente del
programa principal; solo los servicios de placa se reescriben por modelo.

## Capas

| Capa | Archivos | Reutilización |
|---|---|---|
| Decisión (lógica Huawei porteada) | `entel.c/.h`, `temperature.h` | Copiar tal cual si el nuevo equipo usa la misma semántica ADC (tensión A0, temperatura A1, corriente A4, guarda A6). |
| Supervisor de ciclo | `manager.c/.h` | Copiar tal cual: fases BOOT→READY→ARMED→STARTING→RUNNING→VERIFY→OBSERVED, lease con vencimiento absoluto, verificación residual de 30 min. |
| Servicio de sesión | `session.c/.h`, `acquire.c`, `pack.c` | Copiar tal cual; se conectan por callbacks (abajo). |
| Calibración por unidad | `factory.c/.h` | Copiar, pero **verificar los registros NV de cada unidad nueva** antes de agregar su set de parámetros (puntos ADC, gain, offsets). Nunca trasplantar la calibración de otro equipo. |
| Servicios de placa (referencia F317) | `board.c`, `inhibit.c`, `stop_regs.inc` | **Reescribir por modelo**: direcciones CTRL0/CTRL1, bancos/bits GPIO, secuencia ON, conversión de corriente. |
| Ejemplo de aplicación | `examples/charge_screen.h`, `examples/power_only_standalone.c`, `examples/cycle_store.inc` | Referencia de pegado: UI en pantalla, `main` autónomo y sello de un solo uso con rearme manual. Reescribir pantalla/sector según el programa anfitrión. |

## Contrato que debe proveer el programa anfitrión

Declarado en `manager.h` y `session.h`:

```c
uint32_t sys_timer_ms(void);
bool dm_app_ready(void);              /* plataforma lista para medir */
bool dm_app_external(void);           /* alimentación externa presente */
unsigned dm_app_adc(unsigned sel);    /* muestra cruda por selector */
bool f317_inhibit(void);              /* pausa eléctrica (sin encender) */
bool f317_regulated_until(uint32_t deadline_ms); /* aplicar ON hasta el plazo; false si venció */
bool f317_read_path(dm_path_sample *out);        /* corriente con signo µA, seq, path_open independiente */
bool f317_validated_profile(dm_profile *out);    /* límites validados para ESTA placa/pack */
bool f317_acquire_cycle(void);        /* consume el sello de un solo uso */
bool f317_rearm_cycle(void);          /* rearme manual verificado */
bool f317_unit_table(uint16_t table[16]);        /* calibración de la unidad */
bool f317_read_pack(...);             /* ya viene en pack.c (no reimplementar) */
```

## Checklist de portado a otro F317/SC6530C

1. **Volcar y verificar la unidad nueva** (respaldo completo + SHA).
   Extraer sus dos registros NV de calibración y contrastar los
   puntos A0 contra tensión real del pack medida con multitester.
   Agregar el set `(backupOff, lo, hi, gain)` a `factory.c` solo si
   ambas copias coinciden.
2. **Mapear la placa nueva:** ruta USB → regulador/conmutación → pack,
   resistor de sensado en la rama (en el DM-317 es **A**, 0,36 Ω;
   B/C dieron 0 en ambos estados), función del tercer contacto y
   nets de los GPIO de control contra el registro esperado.
3. **Reescribir `board.c`**: direcciones `CHGR_CTRL0/1`, bancos GPIO,
   campo de ajuste de corriente y secuencia ON. Validar con la sonda
   en RAM (BASE → ON → corte → POST) midiendo la caída sobre el
   resistor de sensado en los tres estados antes de integrar.
4. **Reescribir `inhibit.c`/`stop_regs.inc`**: aplicar la secuencia de
   pausa de los dos contextos observados (CC y pausa) con readback.
5. **Sector del sello**: elegir un sector libre fuera del programa y
   de los bancos de datos del nuevo layout; ajustar `DM_SECTOR` y
   `DM_PROGRAM`, escribir cabecera + sello en el instalador y borrar
   solo ese sector en el rearme.
6. **Integración**: llamar `dm_session_boot` al entrar, `dm_session_start`
   solo con acción explícita (o por borde USB para autostart en
   fondo), `dm_session_service` en el loop y `dm_session_stop` ante
   salida. En modo fondo el host sigue usable (audio incluido); solo
   se inhibe la regulación durante escrituras a flash del host
   (p. ej. el autoguardado de batería baja).
7. **Validación**: primero el supervisor con dobles en PC
   (`manager/check*.py`, `bench_stop/check.py` adaptando los mocks),
   después el ciclo completo en RAM, recién entonces instalado y con
   carga supervisada. Correlación externa A4↔ΔV_sense antes de carga
   desatendida.

## Protección de batería baja (lado host)

El gestor de carga no apaga el equipo: eso es del host. Ejemplo
portable en `examples/low_battery_logic.h` (máquina de umbrales pura,
sin dependencias de hardware): aviso a 3400 mV, autoguardado a
3200 mV y apagado a 3100 mV (pack Ni-MH 3 celdas), con contadores
persistentes e histéresis de recuperación a 3500 mV. El host aporta
la lectura filtrada ~1 Hz, la UI de prompt (slot elegible, timeout al
slot actual), su función de guardado y el apagado limpio. Muestreado
solo sin USB: con USB el gestor está cargando y la tensión bajo
corriente no representa descarga.

## Para otro chip/modelo distinto

Se reutilizan `entel.c` (solo si la semántica de canales se mapea:
tensión en cuentas con tabla por unidad, temperatura por tabla,
corriente en cuentas con umbral, guarda auxiliar) y `manager.c`
íntegro. Se reescriben adquisición (`acquire.c` necesita un
`dm_app_adc` con la semántica de selectores del nuevo driver),
`board.c`, inhibición, tabla térmica y todos los parámetros del
perfil. Los umbrales heredados de Huawei (p. ej. timeouts en
evaluaciones) deben reescalarse al período real de decisión del
nuevo entorno y documentarse como supuestos hasta medirlos.
