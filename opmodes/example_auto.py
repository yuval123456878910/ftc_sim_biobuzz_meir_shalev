"""Example RED autonomous:
  1. leave the wall
  2. drive under the red upward CELL (audience side) using the Pinpoint odometry
  3. launch the 4 pre-loaded POLLEN into the CELL (3 NECTAR + 4 POLLEN tips the HIVE)
  4. park in the red LOADING ZONE

Field coordinates are inches, origin at the field center, +x toward blue, +y away from the audience.
"""
import math

from ftc import *

START = (-63.0, 10.0, 0.0)          # x, y, heading(deg) - same as the default red start pose
SHOOT = (-12.75, -54.0, 90.0)       # under the red audience-side CELL, facing it
PARK = (-58.0, 36.0, 0.0)           # overlapping the red LOADING ZONE, off the wall (keeps LEAVE)


@Autonomous(name="Example Red Auto", preselectTeleOp="Example TeleOp")
class ExampleRedAuto(LinearOpMode):
    def runOpMode(self):
        self.fl = self.hardwareMap.get(DcMotor, "frontLeft")
        self.fr = self.hardwareMap.get(DcMotor, "frontRight")
        self.bl = self.hardwareMap.get(DcMotor, "backLeft")
        self.br = self.hardwareMap.get(DcMotor, "backRight")
        self.fl.setDirection(DcMotorSimple.Direction.REVERSE)
        self.bl.setDirection(DcMotorSimple.Direction.REVERSE)
        for m in (self.fl, self.fr, self.bl, self.br):
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE)

        flywheel = self.hardwareMap.get(DcMotorEx, "flywheel")
        feeder = self.hardwareMap.get(Servo, "feeder")
        hood = self.hardwareMap.get(Servo, "hood")
        self.odo = self.hardwareMap.get(GoBildaPinpointDriver, "pinpoint")

        # tell the odometry where we start, so it reports field coordinates
        self.odo.setPosition(Pose2D(DistanceUnit.INCH, START[0], START[1], AngleUnit.DEGREES, START[2]))
        feeder.setPosition(0.0)
        hood.setPosition(0.75)

        self.telemetry.addLine("Example auto initialized")
        self.telemetry.update()
        self.waitForStart()

        flywheel.setPower(0.78)                          # spin up while driving
        self.go_to(-40.0, -40.0, 90.0)
        self.go_to(*SHOOT)

        for i in range(4):                               # fire the 4 pre-loads
            self.sleep(450)                              # flywheel back up to speed, feeder back down
            feeder.setPosition(1.0)
            self.sleep(500)                              # a servo needs ~0.4 s to swing halfway (0.8 s full range)
            feeder.setPosition(0.0)
        flywheel.setPower(0.0)

        self.go_to(-45.0, -50.0, 0.0)
        self.go_to(-45.0, 36.0, 0.0)
        self.go_to(*PARK)
        self.stop_drive()
        while self.opModeIsActive():
            self.telemetry.addLine("Parked")
            self.telemetry.update()

    # ---------------------------------------------------------------- helpers
    def pose(self):
        self.odo.update()
        p = self.odo.getPosition()
        return p.getX(DistanceUnit.INCH), p.getY(DistanceUnit.INCH), p.getHeading(AngleUnit.RADIANS)

    def go_to(self, tx, ty, theading_deg, tol=1.0, timeout=5.0):
        """Field-centric P controller to a pose."""
        timer = ElapsedTime()
        th_t = math.radians(theading_deg)
        while self.opModeIsActive() and timer.seconds() < timeout:
            x, y, h = self.pose()
            ex, ey = tx - x, ty - y
            eh = (th_t - h + math.pi) % (2 * math.pi) - math.pi
            if math.hypot(ex, ey) < tol and abs(eh) < math.radians(2):
                break
            # field error -> robot frame (forward, left)
            fwd = ex * math.cos(h) + ey * math.sin(h)
            left = -ex * math.sin(h) + ey * math.cos(h)
            k = 0.06
            f = Range.clip(fwd * k, -0.8, 0.8)
            s = Range.clip(left * k, -0.8, 0.8)      # + = left
            t = Range.clip(eh * 1.5, -0.6, 0.6)      # + = turn left (CCW)
            self.drive(f, -s, -t)
            self.telemetry.addData("Target", "(%.0f, %.0f, %.0f)", tx, ty, theading_deg)
            self.telemetry.addData("Pose", "(%.1f, %.1f, %.1f)", x, y, math.degrees(h))
            self.telemetry.update()
        self.stop_drive()

    def drive(self, y, x, rx):
        """y = forward, x = strafe right, rx = turn right (clockwise)."""
        d = max(abs(y) + abs(x) + abs(rx), 1.0)
        self.fl.setPower((y + x + rx) / d)
        self.bl.setPower((y - x + rx) / d)
        self.fr.setPower((y - x - rx) / d)
        self.br.setPower((y + x - rx) / d)

    def stop_drive(self):
        for m in (self.fl, self.fr, self.bl, self.br):
            m.setPower(0.0)
