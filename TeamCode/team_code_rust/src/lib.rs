#![feature(try_blocks)]
//! The main code.
use ftc::{
    ftc,
    glam::dvec3,
    hardware::{
        Direction, RunMode,
        config::config,
        limelight::{RunningLimelight3A, results::LLResult},
    },
    pedro::{Pedro, Pose},
    prelude::*,
};

// pub mod pinpoint;

config! {
    CONFIG_NAME = "ftc2026_7000";
    HAS_EXP_HUB = true;

    static IMU = CTRL_HUB/EmbeddedIMU;
    static LEFT_FRONT = CTRL_HUB/Motor.GoBilda5204(0);
    static RIGHT_FRONT = CTRL_HUB/Motor.GoBilda5204(1);
    static LEFT_REAR = CTRL_HUB/Motor.GoBilda5204(2);
    static RIGHT_REAR = CTRL_HUB/Motor.GoBilda5204(3);

    static LIFTER = CTRL_HUB/Servo(0);

    /// Must be kept in even though we don't directly use it as Pedro uses it
    static PINPOINT = CTRL_HUB/I2C.GoBildaPinpoint(1);

    static SPINNER = EXP_HUB/Motor.GoBilda5204(1);
    static PICKUP = EXP_HUB/Motor.GoBilda5204(0);
    static SHOOTER = EXP_HUB/Motor.GoBilda5204(2);

    static LIMELIGHT = CTRL_HUB/Limelight3A("172.29.0.1");
}

/// The current state of one of the hives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HiveState {
    /// The audience side is up.
    Up,
    /// The hive is currently flipping.
    Trans,
    /// The audience side is down.
    Down,
    /// We can't see the april tags.
    Unknown,
}

/// An alliance.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Alliance {
    /// Red
    Red,
    /// Blue
    Blue,
}

/// Info we need to automatically shoot.
#[derive(Clone, Debug)]
pub struct ShootingInfo {
    /// Alliance of this info.
    pub alliance: Alliance,
    /// Current state of the hive.
    pub hive: HiveState,
    /// Current position to shoot at for the hive. None if we're on the wrong side or cannot see the hive's april tags.
    pub shoot_pos: Option<Pose3D>,
}

impl ShootingInfo {
    /// Read the current shooting info from the limelight.
    #[must_use]
    pub fn read(limelight: &RunningLimelight3A, alliance: Alliance) -> Self {
        let info = try {
            let offset = match alliance {
                Alliance::Red => 0,
                Alliance::Blue => 4,
            };

            let a = try {
                #[allow(clippy::identity_op)]
                limelight.switch_pipeline(0 + offset); // audience #1
                let a1 = limelight.result()?;
                limelight.switch_pipeline(1 + offset); // audience #2
                let a2 = limelight.result()?;

                a1.botpose_mt2.average(&a2.botpose_mt2)
            };

            let b = try {
                limelight.switch_pipeline(2 + offset); // far side #1
                let b1 = limelight.result()?;
                limelight.switch_pipeline(3 + offset); // far side #2
                let b2 = limelight.result()?;

                b1.botpose_mt2.average(&b2.botpose_mt2)
            };

            if let Some(a) = a {
                // alliance side
                let hive = match a.pos.y {
                    34.0..=38.0 => HiveState::Down,
                    38.0..47.0 => HiveState::Trans,
                    47.0..=52.0 => HiveState::Up,
                    _ => HiveState::Unknown,
                };
                let shoot_pos = if hive == HiveState::Up { Some(a) } else { None };
                Self {
                    alliance,
                    hive,
                    shoot_pos,
                }
            } else if let Some(b) = b {
                let hive = match b.pos.y {
                    // swap the order of up and down since this is the far side
                    34.0..=38.0 => HiveState::Up,
                    38.0..47.0 => HiveState::Trans,
                    47.0..=52.0 => HiveState::Down,
                    _ => HiveState::Unknown,
                };
                let shoot_pos = if hive == HiveState::Down {
                    Some(b)
                } else {
                    None
                };
                Self {
                    alliance,
                    hive,
                    shoot_pos,
                }
            } else {
                None?
            }
        };
        if let Some(info) = info {
            info
        } else {
            Self {
                alliance,
                hive: HiveState::Unknown,
                shoot_pos: None,
            }
        }
    }
}

/// Base autonomous
#[ftc(name = "Autonomous", group = "001-Main", linear, auto, config = FTC2026_7000)]
pub fn auto(ftc: &ftc::FtcContext) {
    let pedro = ftc.pedro_with_constants(
        "org/firstinspires/ftc/teamcode/pedro/Constants7000",
        Pose::new_degrees(0.0, 0.0, 0.0), // x, y, heading
    );

    let path = pedro.line(pedro.pose(), Pose::new_degrees(0.0, 12.0, 0.0));

    ftc.telemetry().add_data("Status", "Initialized");
    ftc.telemetry().update();

    ftc.wait_for_start();

    ftc.telemetry().add_data("Status", "Running");
    ftc.telemetry().update();

    pedro.follow(path).then(move |ftc| {
        ftc.telemetry().add_data("Status", "Complete");
        ftc.telemetry().update();
        pedro.stop();
    });

    // while pedro.pose().pos.y < 12.0 {
    //     dbg!(pedro.pose());
    //     pedro.manual(0.0, 0.6, 0.0);
    // }

    // let start = Instant::now();

    // while start.elapsed() < Duration::from_millis(500) {
    //     pedro.manual(0.0, 0.6, 0.0);
    // }
}

/// Base teleop
#[ftc(name = "Teleop", group = "001-Main", linear, teleop, config = FTC2026_7000)]
pub fn teleop(ftc: &ftc::FtcContext) {
    let hardware = ftc.hardware();
    let telemetry = ftc.telemetry();

    // let mut motors = Drive::with_default_names(&hardware);
    let pedro = ftc.pedro_with_constants(
        "org/firstinspires/ftc/teamcode/pedro/Constants7000",
        Pose::new_degrees(0.0, 0.0, 0.0),
    );

    //pickup is the motor that powers the intake rubber band wheels
    let pickup = hardware.get(PICKUP);
    pickup.set_direction(Direction::Reverse);

    let shooter = hardware.get(SHOOTER);
    shooter.set_direction(Direction::Reverse);

    //spinner is the motor that sits under the tray and moves the pollen closer to the launcher
    let spinner = hardware.get(SPINNER);

    let lifter = hardware.get(LIFTER);

    let imu = hardware.get(IMU);

    let limelight = hardware.get(LIMELIGHT).set_poll_rate(150).build();

    // you can store it here, or just call the method directly in the body; storing it once is
    // slightly more efficient
    let gamepad1 = ftc.gamepad1();

    let mut alliance = None;

    while ftc.current_stage() == OpModeStage::Init {
        if gamepad1.x() {
            alliance = Some(Alliance::Blue);
        } else if gamepad1.b() {
            alliance = Some(Alliance::Red);
        }
        telemetry.add_data("Status", "Initialized");
        telemetry.add_data(
            "Alliance",
            match alliance {
                None => "Unknown",
                Some(Alliance::Red) => "Red",
                Some(Alliance::Blue) => "Blue",
            },
        );
        telemetry.update();
    }

    if ftc.current_stage() == OpModeStage::Stop {
        return;
    }

    // spinner speed is remembered between loops; starts stopped
    let mut spinner_power: f64 = 0.0;

    while ftc.running() {
        telemetry.add_data("Status", "Running");

        telemetry.add_data(
            "Alliance",
            match alliance {
                None => "Unknown",
                Some(Alliance::Red) => "Red",
                Some(Alliance::Blue) => "Blue",
            },
        );

        telemetry.add_data("Limelight connection status", limelight.connection_info());

        limelight.update_robot_orientation(imu.angles().yaw(AngleUnit::Degree));

        let info = alliance.map(|alliance| ShootingInfo::read(&limelight, alliance));

        let (mut forward, turn, mut strafe) = (
            -gamepad1.left_stick_y(),
            -gamepad1.left_stick_x(),
            gamepad1.right_stick_x(),
        );

        if gamepad1.left_trigger() > 0.75 {
            // fast mode
            forward *= 2.0;
            strafe *= 2.0;
        }

        telemetry.add_data("Forward", forward);
        telemetry.add_data("Turn", turn);
        telemetry.add_data("Strafe", strafe);
        // motors.arcade_drive(forward, turn, strafe);
        pedro.manual(forward, strafe, turn);

        // right trigger runs the intake; holding right bumper runs it in reverse
        let pickup_power: f64 = if gamepad1.y() { -1.0 } else { 1.0 } * gamepad1.right_trigger();

        telemetry.add_data("Pickup", pickup_power);
        pickup.set_power(pickup_power);

        let shooter_power = gamepad1.left_trigger();

        telemetry.add_data("Shooter", shooter_power);
        shooter.set_power(shooter_power);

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

        let lift = gamepad1.x();
        lifter.set_target_position(if lift { 1.0 } else { 0.0 });

        telemetry.add_data("Lifting", if lift { "Yuh huh" } else { "Nuh uh" });

        telemetry.update();
    }
}

pub mod test;
