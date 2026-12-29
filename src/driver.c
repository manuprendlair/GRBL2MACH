/*
  driver.c - driver code for simulator MCU

  Part of grblHAL

  Copyright (c) 2020-2026 Terje Io

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include <string.h>
#include <stdatomic.h>

// On the host, the grbl thread and the simulator thread share one (or few) real
// CPU cores. grbl's main loop and driver_delay_ms's spin loop run at full host
// speed, so without cooperation they starve the simulator thread and burn a
// whole core (process CPU ~= 2x wall). Yielding the host CPU here does NOT change
// simulation timing: the simulated tick at which every event fires is driven by
// the simulator thread's clock/ISRs, not by how often the grbl thread polls.
// It only lets the scheduler hand cycles to the simulator thread when the grbl
// thread would otherwise busy-spin.
#ifndef WIN32
#include <sched.h>
#define sim_yield() sched_yield()
#else
// SwitchToThread() hands the rest of the timeslice to another ready thread
// (the simulator thread) and returns immediately when none is waiting - the
// Windows equivalent of sched_yield(). windows.h comes in via platform.h.
#define sim_yield() SwitchToThread()
#endif

#include "mcu.h"
#include "driver.h"
#include "serial.h"
#include "simulator.h"
#include "eeprom.h"
#include "grbl_eeprom_extensions.h"
#include "grbl_interface.h"
#include "platform.h"
#include "slicer.h"
#include "mcode_alarm.h"
#include "mach3.h"
#include "atc_link.h"
#include "probe_link.h"
#include "irq_lock.h"
#include "rnr/rnr_os.h"

#include "grbl/hal.h"
#include "grbl/nvs_buffer.h"
#include "grbl/planner.h"
#include "grbl/stepper.h"
#include "grbl/state_machine.h"
#include "grbl/system.h"
#include "grbl/machine_limits.h"

#ifndef SQUARING_ENABLED
#define SQUARING_ENABLED 0
#endif

// NOTE: probe_invert, ticks and delay are shared between the grbl thread and the
// simulator thread's ISRs; they need volatile/_Atomic so stores are visible across threads.
static spindle_id_t spindle_id;
static bool probe_cycle = false;    // GRBL2MACH: between probe configure(.., true) and configure(.., false)
static volatile bool probe_invert;
static _Atomic uint32_t ticks = 0;
static volatile delay_t delay = { .ms = 1, .callback = NULL }; // NOTE: initial ms set to 1 for "resetting" systick timer on startup
static on_execute_realtime_ptr on_execute_realtime, on_execute_delay;

void SysTick_Handler (void);
void Stepper_IRQHandler (void);
void Limits0_IRQHandler (void);
void Control_IRQHandler (void);

#if SQUARING_ENABLED
static axes_signals_t motors_0 = {AXES_BITMASK}, motors_1 = {AXES_BITMASK};
void Limits1_IRQHandler (void);
#endif

status_code_t mc_rigid_tapping (plan_line_data_t *pl_data, coord_data_t *target, coord_data_t *position, float pitch, float rpm_multiplier)
{
    return Status_GcodeUnsupportedCommand; // TBC
}

static void driver_delay_ms (uint32_t ms, void (*callback)(void))
{
    // GRBL2MACH: SysTick follows the simulated time, which runs faster than real time when no motion
    // holds it back, and in bursts: a dwell (many 50 ms delays) would be off by several percent.
    // With a machine attached and at rest, the blocking delays (dwells, spindle delays) use the PC clock.
    if(ms && !callback && args.speedup > 1.0f && slicer_enabled() && !timer[STEPPER_TIMER].enable) {
        // A delay that follows closely the previous one starts where it ended: what the core does
        // between the steps of a dwell must not add up.
        static uint64_t last_end = 0;
        uint64_t now = rnr_now_us();
        uint64_t end = (now - last_end < 20000u ? last_end : now) + (uint64_t)ms * 1000u;
        last_end = end;
        while(rnr_now_us() + 2000u < end)
            irq_lock_core_sleep();
        while(rnr_now_us() < end)
            irq_lock_core_yield(true);
        return;
    }

    if((delay.ms = ms) > 0) {
        systick_timer.enable = 1;
        if(!(delay.callback = callback))
            while(delay.ms)
                irq_lock_core_yield(true); // GRBL2MACH: release the interrupt lock and the CPU; delay.ms is decremented by SysTick on the sim thread
    } else if(callback)
        callback();
}

#if SQUARING_ENABLED

inline static void set_step_outputs (axes_signals_t step_out_0)
{
    axes_signals_t step_out_1;

    step_out_1.bits = (step_out_0.bits & motors_1.bits) ^ settings.steppers.step_invert.bits;
    step_out_0.bits = (step_out_0.bits & motors_0.bits) ^ settings.steppers.step_invert.bits;

    mcu_gpio_set(&gpio[STEP_PORT0], step_out_0.bits, AXES_BITMASK);
    mcu_gpio_set(&gpio[STEP_PORT1], step_out_1.bits, AXES_BITMASK);
}

static axes_signals_t getGangedAxes (bool auto_squared)
{
    axes_signals_t ganged = {0};

    if(auto_squared) {
        ganged.x = On;
    } else {
        ganged.x = On;
    }

    return ganged;
}

#else

inline static void set_step_outputs (axes_signals_t step_out)
{
    step_out.bits = (step_out.bits) ^ settings.steppers.step_invert.bits;

    mcu_gpio_set(&gpio[STEP_PORT0], step_out.bits, AXES_BITMASK);
}

#endif

inline static void set_dir_outputs (axes_signals_t dir_out)
{
    mcu_gpio_set(&gpio[DIR_PORT], dir_out.value ^ settings.steppers.dir_invert.mask, AXES_BITMASK);
}

static void stepperEnable (axes_signals_t enable, bool hold)
{
    mcu_gpio_set(&gpio[STEPPER_ENABLE_PORT], enable.value ^ settings.steppers.enable_invert.mask, AXES_BITMASK);
}

// Starts stepper driver ISR timer and forces a stepper driver interrupt callback
static void stepperWakeUp (void)
{
    timer[STEPPER_TIMER].load = 5000;
    timer[STEPPER_TIMER].value = 0;
    mcu_timer_enable(STEPPER_TIMER, true);   // enable + keep timer_enabled_mask in sync

//    hal.stepper_interrupt_callback();   // start the show
}

// Disables stepper driver interrupts
static void stepperGoIdle (bool clear_signals)
{

    timer[STEPPER_TIMER].value = 0;
    timer[STEPPER_TIMER].load = 0;
    mcu_timer_enable(STEPPER_TIMER, false);  // disable + keep timer_enabled_mask in sync

    if(clear_signals) {
        set_step_outputs((axes_signals_t){0});
        set_dir_outputs((axes_signals_t){0});
    }
}

// Sets up stepper driver interrupt timeout, limiting the slowest speed
static void stepperCyclesPerTick (uint32_t cycles_per_tick)
{
    timer[STEPPER_TIMER].load = cycles_per_tick;
    timer[STEPPER_TIMER].value = 0;
    mcu_timer_enable(STEPPER_TIMER, true);   // enable + keep timer_enabled_mask in sync
}

// "Normal" version: Sets stepper direction and pulse pins and starts a step pulse a few nanoseconds later.
// If spindle synchronized motion switch to PID version.
static void stepperPulseStart (stepper_t *stepper)
{
    if(stepper->dir_changed.bits) {
        stepper->dir_changed.bits = 0;
        set_dir_outputs(stepper->dir_out);
    }

    if(stepper->step_out.bits) {
        set_step_outputs(stepper->step_out);
        slicer_step(stepper->step_out.bits, stepper->dir_out.bits);
    }
}

// Delayed pulse version: sets stepper direction and pulse pins and starts a step pulse with an initial delay.
// If spindle synchronized motion switch to PID version.
// TODO: only delay after setting dir outputs?
static void stepperPulseStartDelayed (stepper_t *stepper)
{
    if(stepper->dir_changed.bits) {
        stepper->dir_changed.bits = 0;
        set_dir_outputs(stepper->dir_out);
    }

    if(stepper->step_out.bits) {
        slicer_step(stepper->step_out.bits, stepper->dir_out.bits);
//        next_step_out = stepper->step_out; // Store out_bits
//        PULSE_TIMER->CTL |= TIMER_A_CTL_CLR|TIMER_A_CTL_MC1;
    }
}

static limit_signals_t limitsGetState()
{
    limit_signals_t signals = {0};
    sink_inputs_t in;

    // GRBL2MACH: the machine's inputs, polarity already applied by the sink (--rnr-in). Home
    // switches and limit switches of an axis are one signal for the core, as on most grbl boards.
    if(slicer_get_inputs(&in)) {
        signals.min.mask = in.home | in.limit_pos | in.limit_neg;
        return signals;
    }

    signals.min.value = gpio[LIMITS_PORT0].state.value;

    if (settings.limits.invert.mask)
        signals.min.mask ^= settings.limits.invert.mask;

    return signals;
}

#if SQUARING_ENABLED

// Enable/disable motors for auto squaring of ganged axes
static void StepperDisableMotors (axes_signals_t axes, squaring_mode_t mode)
{
    motors_0.mask = (mode == SquaringMode_A || mode == SquaringMode_Both ? axes.mask : 0);
    motors_1.mask = (mode == SquaringMode_B || mode == SquaringMode_Both ? axes.mask : 0);
}

// Returns limit state as an axes_signals_t variable.
// Each bitfield bit indicates an axis limit, where triggered is 1 and not triggered is 0.
static limit_signals_t limitsGetHomeState()
{
    limit_signals_t signals = {0};

    if(motors_0.mask) {

        signals.min.mask = gpio[LIMITS_PORT0].state.value;

        if (settings.limits.invert.mask)
            signals.min.mask ^= settings.limits.invert.mask;
    }

    if(motors_1.mask) {

       signals.max.mask = gpio[LIMITS_PORT1].state.value;

        if (settings.limits.invert.mask)
            signals.max.mask ^= settings.limits.invert.mask;
    }

    return signals;
}

#endif

static void limitsEnable (bool on, axes_signals_t homing_cycle)
{
    // GRBL2MACH: hard limits from the machine's switches, outside homing cycles
    slicer_arm_hard_limits(on && homing_cycle.mask == 0);

    gpio[LIMITS_PORT0].irq_mask.mask = on ? AXES_BITMASK : 0;
    gpio[LIMITS_PORT0].irq_state.mask = 0;

  #if SQUARING_ENABLED
    gpio[LIMITS_PORT1].irq_mask.mask = on ? AXES_BITMASK : 0;
    gpio[LIMITS_PORT1].irq_state.mask = 0;

    hal.limits.get_state = homing_cycle.mask != 0 ? limitsGetHomeState : limitsGetState;
  #endif
}

static control_signals_t systemGetState (void)
{
    control_signals_t signals;

    signals.mask = gpio[CONTROL_PORT].state.value;
	signals.limits_override = settings.control_invert.limits_override;
    // GRBL2MACH: a failed slice sink (controller lost) is reported as a motor fault
    signals.motor_fault = slicer_motor_fault();

    if(settings.control_invert.mask)
        signals.mask ^= settings.control_invert.mask;

    // GRBL2MACH: the controller's own e-stop input (after inversion: it is already active high)
    if(slicer_estop())
        signals.e_stop = On;

    return signals;
}

static void probeConfigureInvertMask (bool is_probe_away, bool probing)
{
    // GRBL2MACH: probing towards the probe: the machine stops by itself on contact. At the end of
    // the cycle, take its position and the position where it touched.
    probe_cycle = probing;
    if(probing) {
        // The core now checks that the probe is free. The machine still runs the end of the move
        // before (a retract after a first touch): wait for it, else the probe reads as touching.
        if(!slicer_wait_machine_idle(2000))
            fprintf(stderr, "[driver] machine not at rest before a probing move: probe state may be stale\n");
        slicer_set_phase(is_probe_away ? Slice_Program : Slice_Probe, 0);
    } else
        slicer_probe_end();

  probe_invert = settings.probe.invert_probe_pin;

  if (is_probe_away)
      probe_invert ^= is_probe_away;
}

// GRBL2MACH: two probes. The main probe (P0) is the Mach3 profile's Probe input; the toolsetter
// (P1) is set with $450 (input) and $451 (active low). G38.x P<n> or the toolsetter auto-select
// ($65 bit 3, probing at the G59.3 position) choose the probe; the sink declares it to the
// controller before the probing move.
static probe_id_t probe_selected = Probe_Default;


static bool probeSelect (probe_id_t probe_id)
{
    if(probe_id > Probe_Toolsetter)
        return false;

    probe_selected = probe_id;
    slicer_select_probe(probe_id == Probe_Toolsetter ? SINK_PROBE_TOOLSETTER : SINK_PROBE_MAIN);

    return true;
}

static bool probeIsTriggered (probe_id_t probe_id)
{
    sink_inputs_t in;

    return slicer_get_inputs(&in) && (probe_id == Probe_Toolsetter ? in.toolsetter : in.main_probe);
}

// Toolsetter settings, kept in EEPROM.DAT: the Mach3 profile has no such input
typedef struct {
    uint8_t input;      // IN1..IN12, 0 = none
    bool active_low;
    bool guard;         // probe protection during moves that are not probing moves ($452)
} toolsetter_settings_t;

static toolsetter_settings_t toolsetter;
static nvs_address_t toolsetter_nvs;

static void toolsetter_apply (void)
{
    slicer_set_toolsetter(toolsetter.input, toolsetter.active_low);
    slicer_set_probe_guard(toolsetter.guard);
}

static status_code_t set_toolsetter_input (setting_id_t id, uint_fast16_t value)
{
    if(value > 12)
        return Status_SettingValueOutOfRange;
    if(!slicer_set_toolsetter((uint8_t)value, toolsetter.active_low))
        return Status_SettingValueOutOfRange;   // the main probe input

    toolsetter.input = (uint8_t)value;

    return Status_OK;
}

static uint32_t get_toolsetter_input (setting_id_t id)
{
    return toolsetter.input;
}

bool driver_has_toolsetter (void)
{
    return toolsetter.input != 0;
}

static status_code_t set_toolsetter_low (setting_id_t id, uint_fast16_t value)
{
    toolsetter.active_low = value != 0;
    toolsetter_apply();

    return Status_OK;
}

static uint32_t get_toolsetter_low (setting_id_t id)
{
    return toolsetter.active_low;
}

static status_code_t set_probe_guard (setting_id_t id, uint_fast16_t value)
{
    toolsetter.guard = value != 0;
    slicer_set_probe_guard(toolsetter.guard);

    return Status_OK;
}

static uint32_t get_probe_guard (setting_id_t id)
{
    return toolsetter.guard;
}

PROGMEM static const setting_detail_t toolsetter_settings[] = {
    { Setting_UserDefined_0, Group_Probing, "Toolsetter input", NULL, Format_Int8, "#0", "0", "12", Setting_NonCoreFn, set_toolsetter_input, get_toolsetter_input, NULL },
    { Setting_UserDefined_1, Group_Probing, "Toolsetter input active low", NULL, Format_Bool, NULL, NULL, NULL, Setting_NonCoreFn, set_toolsetter_low, get_toolsetter_low, NULL },
    { Setting_UserDefined_2, Group_Probing, "Probe protection", NULL, Format_Bool, NULL, NULL, NULL, Setting_NonCoreFn, set_probe_guard, get_probe_guard, NULL }
};

PROGMEM static const setting_descr_t toolsetter_descriptions[] = {
    { Setting_UserDefined_0, "Controller input IN1..IN12 of the toolsetter, 0 = none (one probe only). "
                             "Selected with G38.x P1, or automatically when probing at the G59.3 position with $65 bit 3 set." },
    { Setting_UserDefined_1, "Set when the toolsetter input reads low when the tool touches it." },
    { Setting_UserDefined_2, "Stops the machine with ALARM:13 when a probe starts touching during a move that is not a probing move (G0, G1, jog, homing). "
                             "During a probing move, the probe not selected always stops it." }
};

static void toolsetter_save (void)
{
    hal.nvs.memcpy_to_nvs(toolsetter_nvs, (uint8_t *)&toolsetter, sizeof(toolsetter), true);
}

static void toolsetter_restore (void)
{
    toolsetter.input = 0;
    toolsetter.active_low = false;
    toolsetter.guard = false;
    toolsetter_save();
}

static void toolsetter_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&toolsetter, toolsetter_nvs, sizeof(toolsetter), true) != NVS_TransferResult_OK ||
        toolsetter.input > 12)
        toolsetter_restore();
    slicer_set_probe_guard(toolsetter.guard);
    if(!slicer_set_toolsetter(toolsetter.input, toolsetter.active_low)) {
        fprintf(stderr, "[driver] toolsetter on the main probe input IN%u: toolsetter disabled ($450=0)\n", toolsetter.input);
        toolsetter.input = 0;
        toolsetter_apply();
    }
}

// Returns the probe connected and triggered pin states.
probe_state_t probeGetState (void)
{
    probe_state_t state = {0};

    state.value = mcu_gpio_get(&gpio[PROBE_PORT], PROBE_MASK);

    // GRBL2MACH: the machine's probe input, polarity applied by the sink (--rnr-in)
    sink_inputs_t in;
    if(slicer_get_inputs(&in)) {
        state.connected = On;
        // During a probing cycle, the selected probe only. At rest, either probe: the sender's probe
        // LED (Pn:P) then shows a touch on the toolsetter too, as it would with both probes wired on
        // one input (the selection only happens when a probing move starts).
        state.triggered = probe_cycle ? in.probe : (in.main_probe || in.toolsetter);
    }
    state.probe_id = probe_selected;

    state.triggered ^= probe_invert;

    return state;
}

static uint_fast16_t spindleGetPWM (spindle_ptrs_t *spindle, float rpm);

// Start or stop spindle
static void spindleSetState (spindle_ptrs_t *spindle, spindle_state_t state, float rpm)
{
    mcu_gpio_set(&gpio[SPINDLE_PORT], state.value ^ settings.pwm_spindle.invert.mask, SPINDLE_MASK);
    slicer_set_spindle(state.on, state.ccw, (uint16_t)spindleGetPWM(spindle, rpm));   // GRBL2MACH
}

// Variable spindle control functions

// Sets spindle speed
static void spindle_set_speed (spindle_ptrs_t *spindle, uint_fast16_t pwm_value)
{
    slicer_set_spindle_pwm((uint16_t)pwm_value);   // GRBL2MACH
}

static uint_fast16_t spindleGetPWM (spindle_ptrs_t *spindle, float rpm)
{
    // GRBL2MACH: duty cycle in 1/SLICE_PWM_PERIOD, linear from $35 (percent) at the minimum speed ($31)
    // to $36 (percent) at the maximum speed ($30), as grblHAL does. With the defaults ($31=0, $35=0,
    // $36=100) it is proportional to the speed, like Mach3 (S12000 with a 24000 rpm spindle = 500/1000).
    // $36 below 100 caps the analog output, e.g. a 0-10 V input fed by a converter that reaches 12 V.
    float min = settings.pwm_spindle.rpm_min, max = settings.pwm_spindle.rpm_max;
    float duty_min = settings.pwm_spindle.pwm_min_value, duty_max = settings.pwm_spindle.pwm_max_value, duty;

    if(rpm <= 0.0f || max <= 0.0f)
        return 0;

    duty_min = duty_min < 0.0f ? 0.0f : (duty_min > 100.0f ? 100.0f : duty_min);
    duty_max = duty_max < duty_min ? duty_min : (duty_max > 100.0f ? 100.0f : duty_max);

    if(rpm >= max || max <= min)
        duty = duty_max;
    else if(rpm <= min)
        duty = duty_min;
    else
        duty = duty_min + (rpm - min) * (duty_max - duty_min) / (max - min);

    return (uint_fast16_t)(duty * SLICE_PWM_PERIOD / 100.0f + 0.5f);
}

// Start or stop spindle
static void spindleSetStateVariable (spindle_ptrs_t *spindle, spindle_state_t state, float rpm)
{
    mcu_gpio_set(&gpio[SPINDLE_PORT], state.value ^ settings.pwm_spindle.invert.mask, SPINDLE_MASK);
    slicer_set_spindle(state.on, state.ccw, (uint16_t)spindleGetPWM(spindle, rpm));   // GRBL2MACH
}

// GRBL2MACH: auxiliary digital outputs P0..P3 (M62-M65) = controller outputs OUT1..OUT4. The sink
// ignores those the profile gives to the spindle or the coolant.
#define N_AUX_OUT 4

static io_ports_data_t aux_ports = { .out.n_ports = N_AUX_OUT };
static xbar_t aux_pins[N_AUX_OUT];
static const char *aux_names[N_AUX_OUT] = { "OUT1", "OUT2", "OUT3", "OUT4" };
static bool aux_state[N_AUX_OUT];

static void auxDigitalOut (uint8_t port, bool on)
{
    if(port < N_AUX_OUT) {
        aux_state[port] = on;
        slicer_set_aux(port, on);
    }
}

static float auxGetValue (xbar_t *pin)
{
    return pin->id < N_AUX_OUT && aux_state[pin->id] ? 1.0f : 0.0f;
}

static xbar_t *auxGetPinInfo (io_port_direction_t dir, uint8_t port)
{
    if(dir != Port_Output || port >= N_AUX_OUT)
        return NULL;

    xbar_t *pin = &aux_pins[port];

    memset(pin, 0, sizeof(xbar_t));
    pin->id = port;
    pin->function = (pin_function_t)(Output_Aux0 + port);
    pin->group = PinGroup_AuxOutput;
    pin->pin = port + 1;
    pin->description = aux_names[port];
    pin->cap.output = On;
    pin->mode.output = On;
    pin->get_value = auxGetValue;

    return pin;
}

static void auxSetPinDescription (io_port_direction_t dir, uint8_t port, const char *s)
{
    // the controller outputs keep their names
}

// Returns spindle state in a spindle_state_t variable
static spindle_state_t spindleGetState (spindle_ptrs_t *spindle)
{
    spindle_state_t state = {0};

    state.value = gpio[SPINDLE_PORT].state.value ^ settings.pwm_spindle.invert.mask;

    return state;
}

static bool spindleConfig (spindle_ptrs_t *spindle)
{
    if(spindle == NULL)
        return false;

	static spindle_pwm_t spindle_pwm;

    spindle->context.pwm = &spindle_pwm;
	spindle_precompute_pwm_values(spindle, &spindle_pwm, &settings.pwm_spindle, 1000000);

    // GRBL2MACH: copies the new speed range ($30, $31) to the enabled spindle, as hardware drivers
    // do: without it, $30 only took effect after a restart
    spindle_update_caps(spindle, spindle->cap.variable ? &spindle_pwm : NULL);

    return true;
}

static void coolantSetState (coolant_state_t mode)
{
    mcu_gpio_set(&gpio[COOLANT_PORT], mode.value ^ settings.coolant.invert.mask, COOLANT_MASK);
    slicer_set_coolant(mode.flood, mode.mist);    // GRBL2MACH
}

static coolant_state_t coolantGetState (void)
{
    coolant_state_t state = {0};

    state.value = gpio[COOLANT_PORT].state.value ^ settings.coolant.invert.mask;

    return state;
}

// Helper functions for setting/clearing/inverting individual bits atomically (uninterruptable)

static void bitsSetAtomic (volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
    __atomic_fetch_or(ptr, bits, __ATOMIC_SEQ_CST);
}

static uint_fast16_t bitsClearAtomic (volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
    return __atomic_fetch_and(ptr, (uint_fast16_t)~bits, __ATOMIC_SEQ_CST);
}

static uint_fast16_t valueSetAtomic (volatile uint_fast16_t *ptr, uint_fast16_t value)
{
    return __atomic_exchange_n(ptr, value, __ATOMIC_SEQ_CST);
}

// GRBL2MACH: a maximum travel ($130-$133) changed after homing. grblHAL then takes the axis off
// the homed axes without a word, and soft limits and jog clipping stop applying to it until the
// next homing: a jog can run into the mechanical stop. When the axis' machine coordinates do not
// depend on the travel (origin set where homing ends, $22 bit 3, or homing in the positive
// direction), the bridge keeps it homed and applies the new travel at once. Otherwise
// (coordinates counted from the far end of the travel) it raises ALARM:11, homing required.
// homed_seen is sampled on every pass of the core's main loop, so it holds the homed axes from
// just before the setting was written.
static axes_signals_t homed_seen;
static float travel_seen[N_AXIS];
static bool travel_known;

static void check_travel_change (settings_t *settings)
{
    axes_signals_t kept = {0}, lost = {0};

    for(uint_fast8_t idx = 0; travel_known && idx < N_AXIS; idx++) {
        if(settings->axis[idx].max_travel == travel_seen[idx] || !(homed_seen.mask & bit(idx)) || (sys.homed.mask & bit(idx)))
            continue;
        if(!settings->homing.flags.force_set_origin && (settings->homing.dir_mask.value & bit(idx)))
            lost.mask |= bit(idx);
        else
            kept.mask |= bit(idx);
    }

    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        travel_seen[idx] = settings->axis[idx].max_travel;
    travel_known = true;

    if(kept.mask) {
        sys.homed.mask |= kept.mask;
        limits_set_work_envelope();
        report_add_realtime(Report_Homed);
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
            if(kept.mask & bit(idx))
                fprintf(stderr, "[limits] max travel of %c changed after homing: still homed, soft limits follow the new travel (%.3f mm)\n",
                         "XYZABC"[idx], -settings->axis[idx].max_travel);
    }
    if(lost.mask) {
        fprintf(stderr, "[limits] max travel changed after homing on axes 0x%02X, whose coordinates depend on it: ALARM:11, home the machine\n", (unsigned)lost.mask);
        system_raise_alarm(Alarm_HomingRequired);
        grbl.report.feedback_message(Message_HomingCycleRequired);
    }
    homed_seen = sys.homed;
}

void settings_changed (settings_t *settings, settings_changed_flags_t changed)
{
    mach3_settings_changed();   // GRBL2MACH: write changed settings back to the Mach3 profile
    check_travel_change(settings);

    if(changed.spindle) {
        spindleConfig(spindle_get_hal(spindle_id, SpindleHAL_Configured));
        if(spindle_id == spindle_get_default())
            spindle_select(spindle_id);
    }

#if SQUARING_ENABLED
    hal.stepper.disable_motors((axes_signals_t){0}, SquaringMode_Both);
#endif
}

bool driver_setup (settings_t *settings)
{
    // GRBL2MACH: stop the slice sink on every core reset
    slicer_attach_core();
    mach3_attach_core();        // GRBL2MACH: settings from the machine's Mach3 profile, and back

    timer[STEPPER_TIMER].prescaler = 0;
    timer[STEPPER_TIMER].irq_enable = 1;
    mcu_register_irq_handler(Stepper_IRQHandler, Timer0_IRQ);

    gpio[STEPPER_ENABLE_PORT].dir.mask = AXES_BITMASK;
    gpio[STEP_PORT0].dir.mask = AXES_BITMASK;
    gpio[DIR_PORT].dir.mask = AXES_BITMASK;

    gpio[COOLANT_PORT].dir.mask = COOLANT_MASK;
    gpio[SPINDLE_PORT].dir.mask = SPINDLE_MASK;

    gpio[LIMITS_PORT0].dir.mask = AXES_BITMASK;
    gpio[LIMITS_PORT0].rising.mask = AXES_BITMASK;
    mcu_register_irq_handler(Limits0_IRQHandler, LIMITS_IRQ0);

#if SQUARING_ENABLED
    gpio[STEP_PORT1].dir.mask = AXES_BITMASK;

    gpio[LIMITS_PORT1].dir.mask = AXES_BITMASK;
    gpio[LIMITS_PORT1].rising.mask = AXES_BITMASK;
    mcu_register_irq_handler(Limits1_IRQHandler, LIMITS_IRQ1);
#endif

    gpio[CONTROL_PORT].dir.mask = CONTROL_MASK;
    gpio[CONTROL_PORT].rising.mask = CONTROL_MASK;
    gpio[CONTROL_PORT].irq_mask.mask = CONTROL_MASK;
    mcu_register_irq_handler(Control_IRQHandler, CONTROL_IRQ);

    mcu_gpio_in(&gpio[PROBE_PORT], PROBE_CONNECTED_BIT, PROBE_CONNECTED_BIT); // default to connected

    grbl.on_settings_changed(settings, (settings_changed_flags_t){0});
    hal.stepper.go_idle(true);
    spindle_ptrs_t* spindle;

    if((spindle = spindle_get(0))) {
        spindle->set_state(spindle, (spindle_state_t){0}, 0.0f);
    }

    hal.coolant.set_state((coolant_state_t){0});

    return settings->version.id == 23;
}

// used to inject a sleep in grbl main loop,
// ensures hardware simulator gets some cycles in "parallel"
void sim_process_realtime (uint_fast16_t state)
{
    // heartbeat for the simulator thread: the boot sequence (which flushes the
    // input stream) is done and the main loop has run since the last beat.
    // The serial feed is paced against it so a burst of simulated time cannot
    // deliver input faster than the grbl thread consumes it - mirroring real
    // hardware, where the main loop runs many times between two serial bytes.
    sim.grbl_pulse++;

    grbl_print_recent_block(); // on this (grbl) thread, which owns the planner

    // GRBL2MACH: refill the step segment buffer before giving way. A cancelled jog or a stop leaves
    // only two segments in it (fast hold), which the core replaces with its deceleration later in
    // this pass; the simulated interrupts run in bursts and could use them up meanwhile, and the
    // machine would stop dead, with no ramp. On a microcontroller the core simply gets there first.
    if(state_get() & (STATE_CYCLE|STATE_HOLD|STATE_SAFETY_DOOR|STATE_HOMING|STATE_SLEEP|STATE_JOG))
        st_prep_buffer();

    // GRBL2MACH: let pending interrupts run. With nothing to do (no input to parse, or a full planner
    // that cannot take it), sleep instead of spinning at full host speed: on a two-core PC, that
    // spinning takes the CPU from the simulator thread and the sender. Each pass fills the whole
    // stepper segment buffer, which holds far more than 1 ms of motion.
    // Input the core does not read counts as nothing to do: it is waiting for the end of the motion
    // (M3, M5, G4...: protocol_buffer_synchronize) with the sender's next lines already received.
    // A few passes without a read, as a byte may just have come in between two passes.
    static uint_fast16_t rx_read_position = 0;
    static uint_fast8_t passes_without_read = 0;
    uint_fast16_t rx_position = serialRxReadPosition();
    if(rx_position != rx_read_position || !hal.stream.get_rx_buffer_count() || hal.stream.type != StreamType_Serial)
        passes_without_read = 0;
    else if(passes_without_read < 3)
        passes_without_read++;
    rx_read_position = rx_position;

    if(plan_check_full_buffer() || passes_without_read == 3 || (!hal.stream.get_rx_buffer_count() && !simulate_serial_pending()))
        irq_lock_core_sleep();
    else
        irq_lock_core_yield(true);
    slicer_core_poll(); // GRBL2MACH: slicer work on the core thread (reconnection)
    probe_link_poll(); // GRBL2MACH: cycles of the probing page of the window (before the controlled stop: it may ask for one)
    slicer_safe_stop_poll(); // GRBL2MACH: controlled stop (client gone, program closing)
    atc_link_poll(); // GRBL2MACH: machine state for the tool changer page of the window
    slicer_jog_poll(); // GRBL2MACH: jog cancelled: the machine stops at once
    homed_seen = sys.homed; // GRBL2MACH: homed axes before any setting change (check_travel_change)
    if(sim.greet_client) { // GRBL2MACH: a new TCP client gets the welcome message, as after a controller reset
        sim.greet_client = false;
        grbl.report.init_message(hal.stream.write);
    }
    on_execute_realtime(state);
}

// GRBL2MACH: the core's homing loop (limits_go_home) never goes through the realtime hook: it comes
// here on every pass, and without this sleep it spins at full host speed for the whole cycle. On a
// two-core PC that takes a core from the simulator thread and the sender, the slices come late and
// the controller, starved, stops dead in the middle of the move. Each pass of that loop refills the
// stepper segment buffer, which holds far more than 1 ms of motion.
static void sim_process_delay (uint_fast16_t state)
{
    if(state == STATE_HOMING)
        irq_lock_core_sleep();

    on_execute_delay(state);
}

uint32_t millis (void)
{
    // GRBL2MACH: the core polls the clock in its waiting loops (task_execute(), stream TX
    // blocking, ...). If an interrupt is waiting for the lock, let it run here, otherwise
    // a loop waiting for an interrupt would never end. No-op on other threads.
    irq_lock_core_yield(false);

    return ticks;
}

bool driver_delay_pending (void)
{
    return delay.ms != 0;
}

__attribute__((weak)) void board_init (void)
{
    // NOOP
}

bool driver_init ()
{
    mcu_reset();

    mcu_register_irq_handler(SysTick_Handler, Systick_IRQ);

    systick_timer.load = F_CPU / 1000 - 1;
    systick_timer.irq_enable = 1;
    systick_timer.enable = 1;

    hal.info = "Simulator";
    hal.driver_version = "261007";
    hal.driver_setup = driver_setup;
    hal.rx_buffer_size = RX_BUFFER_SIZE;
    hal.f_step_timer = F_CPU;
    hal.delay_ms = driver_delay_ms;
    grbl.on_settings_changed = settings_changed;

    on_execute_realtime = grbl.on_execute_realtime;
    grbl.on_execute_realtime = sim_process_realtime;
    on_execute_delay = grbl.on_execute_delay;
    grbl.on_execute_delay = sim_process_delay;

    hal.stepper.wake_up = stepperWakeUp;
    hal.stepper.go_idle = stepperGoIdle;
    hal.stepper.enable = stepperEnable;
    hal.stepper.cycles_per_tick = stepperCyclesPerTick;
    hal.stepper.pulse_start = stepperPulseStart;
#if SQUARING_ENABLED
    hal.stepper.get_ganged = getGangedAxes;
    hal.stepper.disable_motors = StepperDisableMotors;
#endif

    hal.limits.enable = limitsEnable;
    hal.limits.get_state = limitsGetState;

    hal.coolant.set_state = coolantSetState;
    hal.coolant.get_state = coolantGetState;

    hal.probe.get_state = probeGetState;
    hal.probe.configure = probeConfigureInvertMask;
    // GRBL2MACH: main probe and toolsetter
    if(slicer_enabled()) {
        static setting_details_t toolsetter_details = {
            .settings = toolsetter_settings,
            .n_settings = sizeof(toolsetter_settings) / sizeof(setting_detail_t),
            .descriptions = toolsetter_descriptions,
            .n_descriptions = sizeof(toolsetter_descriptions) / sizeof(setting_descr_t),
            .save = toolsetter_save,
            .load = toolsetter_load,
            .restore = toolsetter_restore
        };
        hal.probe.select = probeSelect;
        hal.probe.is_triggered = probeIsTriggered;
        hal.driver_cap.toolsetter = On;
        if((toolsetter_nvs = nvs_alloc(sizeof(toolsetter_settings_t))))
            settings_register(&toolsetter_details);
    }

    static const spindle_ptrs_t spindle = {
        .type = SpindleType_PWM,
        .cap.variable = On,
        .cap.direction = On,
        .config = spindleConfig,
        .get_pwm = spindleGetPWM,
        .update_pwm = spindle_set_speed,
        .set_state = spindleSetState,
        .get_state = spindleGetState
    };

    spindle_register(&spindle, "Spindle");   // GRBL2MACH: name shown by senders (gSender's spindle list)

    hal.control.get_state = systemGetState;
/*
    hal.show_message = showMessage;
*/

    memcpy(&hal.stream, serialInit(), sizeof(io_stream_t));
    hal.nvs.type = NVS_EEPROM;
    hal.nvs.get_byte = eeprom_get_char;
    hal.nvs.put_byte = eeprom_put_char;
    hal.nvs.memcpy_to_nvs = memcpy_to_eeprom;
    hal.nvs.memcpy_from_nvs = memcpy_from_eeprom;

    hal.set_bits_atomic = bitsSetAtomic;
    hal.clear_bits_atomic = bitsClearAtomic;
    hal.set_value_atomic = valueSetAtomic;
    hal.get_elapsed_ticks = millis;

    hal.coolant_cap.flood = On;
    hal.coolant_cap.mist = On;
    // hal.driver_cap.software_debounce = On;
    // This is required for the hal to initialize properly!
    hal.driver_cap.step_pulse_delay = On;

    hal.signals_cap.safety_door_ajar = On;
    hal.signals_cap.motor_fault = On;   // GRBL2MACH: controller lost
    hal.signals_cap.e_stop = slicer_enabled();  // GRBL2MACH: e-stop input of the controller
    hal.driver_cap.control_pull_up = On;
    hal.driver_cap.limits_pull_up = On;
    hal.driver_cap.probe_pull_up = On;
	
    // GRBL2MACH: auxiliary outputs
    static io_digital_t aux = {
        .ports = &aux_ports,
        .digital_out = auxDigitalOut,
        .get_pin_info = auxGetPinInfo,
        .set_pin_description = auxSetPinDescription
    };
    ioports_add_digital(&aux);

    mcode_alarm_init();    // GRBL2MACH: M101, alarm raised by a macro
    probe_link_init();     // GRBL2MACH: probing page of the window

	board_init();

    // no need to move version check before init - compiler will fail any signature mismatch for existing entries
    return hal.version == 10;
}

// True while motion is still to come from the core: a planned block, or a homing/probing system
// motion whose last segment is not prepared yet.
static bool motion_planned (void)
{
    return !sys.step_control.end_motion && (sys.step_control.execute_sys_motion || plan_get_current_block());
}

// Main stepper driver
void Stepper_IRQHandler (void)
{
    // GRBL2MACH: the core takes an empty segment buffer for the end of the motion. On a busy host the
    // core thread may simply be late with the next segments (famine): going idle then would end the
    // cycle with motion still planned, and the segments prepared afterwards would never run. Wait for
    // them instead: the stepper timer keeps running, the machine pauses, the motion resumes intact.
    static bool starving = false;

    if(st_segment_buffer_empty() && motion_planned()) {
        if(!starving) {
            starving = true;
            slicer_report_starved();
        }
        return;
    }
    starving = false;

    hal.stepper.interrupt_callback();
}

void Control_IRQHandler (void)
{
    gpio[CONTROL_PORT].irq_state.value = ~CONTROL_MASK;
    hal.control.interrupt_callback(hal.control.get_state());
}

void Limits0_IRQHandler (void)
{
    gpio[LIMITS_PORT0].irq_state.value = (uint8_t)~AXES_BITMASK;
    hal.limits.interrupt_callback(hal.limits.get_state());
}

#if SQUARING_ENABLED

void Limits1_IRQHandler (void)
{
    gpio[LIMITS_PORT1].irq_state.value = (uint8_t)~AXES_BITMASK;
    hal.limits.interrupt_callback(hal.limits.get_state());
}

#endif

// Interrupt handler for 1 ms interval timer
void SysTick_Handler (void)
{
    ticks++;

    if(delay.ms && --delay.ms == 0) {
//        systick_timer.enable = 0;
        if(delay.callback) {
            delay.callback();
            delay.callback = NULL;
        }
    }
}
