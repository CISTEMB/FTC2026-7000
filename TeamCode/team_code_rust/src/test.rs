//! Test opmodes.

use ftc::prelude::*;

use crate::{FTC2026_7000, PICKUP, SPINNER};

/// Base teleop
#[ftc(name = "Test: Pickup Motor", group = "Test", linear, teleop, config = FTC2026_7000)]
pub fn pickup_motor(ftc: &ftc::FtcContext) {
    let hardware = ftc.hardware();
    let telemetry = ftc.telemetry();

    // pickup is the motor that powers the intake rubber band wheels
    let pickup = hardware.get(PICKUP);
    pickup.set_direction(Direction::Reverse);

    // spinner is the motor that sits under the tray and moves the pollen closer to the launcher
    let spinner = hardware.get(SPINNER);

    telemetry.add_data("Status", "Initialized");
    telemetry.update();

    ftc.wait_for_start();

    // you can store it here, or just call the method directly in the body; storing it once is
    // slightly more efficient
    let gamepad1 = ftc.gamepad1();

    // spinner speed is remembered between loops; starts stopped
    let mut spinner_power: f64 = 0.0;

    // X cycles the pickup motor through fixed test powers: off -> 50% -> 60% -> ... -> 100% -> off
    const TEST_POWERS: [f64; 11] = [0.5, 0.55, 0.6, 0.65, 0.7, 0.75, 0.8, 0.85, 0.9, 0.95, 1.0];
    let mut test_power_index: Option<usize> = None;

    while ftc.running() {
        telemetry.add_data("Status", "Running");

        let mut pickup_power: f64 = 0.0;

        if gamepad1.x_just_pressed() {
            test_power_index = match test_power_index {
                None => Some(0),                                      // off -> first speed
                Some(i) if i + 1 < TEST_POWERS.len() => Some(i + 1),  // next speed
                Some(_) => None,                                      // past 100% -> off
            };
        }

        // while a test power is selected it overrides the trigger
        if let Some(i) = test_power_index {
            pickup_power = TEST_POWERS[i];
        }

        telemetry.add_data("Pickup", pickup_power);
        pickup.set_power(pickup_power);

        // A toggles the spinner forward on/off
        if gamepad1.a_just_pressed() {
            spinner_power = if spinner_power > 0.0 { 0.0 } else { -0.5 };
        }
        // B toggles the spinner in reverse on/off
        if gamepad1.b_just_pressed() {
            spinner_power = if spinner_power < 0.0 { 0.0 } else { 0.5 };
        }

        if gamepad1.a() && gamepad1.b() {
            spinner_power = 0.0;
        }

        telemetry.add_data("Spinner", spinner_power);
        spinner.set_power(spinner_power);

        telemetry.update();
    }
}
