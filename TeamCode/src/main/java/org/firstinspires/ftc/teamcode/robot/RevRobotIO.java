package org.firstinspires.ftc.teamcode.robot;

import java.util.*;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.pedropathing.follower.Follower;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.pedro.*;
import org.firstinspires.ftc.teamcode.state.*;
import org.firstinspires.ftc.teamcode.turret.*;
import org.firstinspires.ftc.teamcode.vision.pieces.*;
import org.firstinspires.ftc.teamcode.scoring.*;
import org.firstinspires.ftc.teamcode.math.FilteredDerivative;

/** Configured SDK implementation with final independent output/freshness interlocks. */
public final class RevRobotIO implements RobotIO {
    private final RobotHardwareConfig.Settings settings;
    private Follower follower;
    private PedroRobotStateSource source;
    private final RobotStateEstimator estimator=new RobotStateEstimator();
    private final RobotStateHistory history=new RobotStateHistory();
    private final TurretPoseHistory turretHistory=new TurretPoseHistory();
    private GoBildaPinpointDriver pinpoint;
    private RevTurretIO turret;
    private FlywheelPair flywheel;
    private DcMotor intake,transfer;
    /** Final feeder: goBILDA dual-mode servo in continuous mode. */
    private CRServo feeder;
    private Servo hood,compression;
    private AnalogInput pitchSensor,gapSensor;
    private AnalogVoltageHealth pitchHealth,gapHealth;
    private final FilteredDerivative pitchRate=new FilteredDerivative(LauncherFeedback.DEFAULT_RATE_TAU_SEC);
    private final FilteredDerivative gapRate=new FilteredDerivative(LauncherFeedback.DEFAULT_RATE_TAU_SEC);
    private LauncherFeedback launcher;
    private DigitalChannel entry,stage,exit;
    private BooleanDebouncer entryDebounce,stageDebounce,exitDebounce;
    private final List<DcMotor> motors=new ArrayList<DcMotor>();
    private LimelightTargetSource target;
    private long lastReadNanos;
    private boolean healthy,fault;
    private Health lastHealth;
    private double lastDt;
    private HuskyLensWorker floor;
    private RevBasicDrive recoveryDrive;
    private boolean recovering;
    private final HubBulkCache bulk;
    private boolean lastPinpointHealthy = false;
    private double lastPinpointCheckSec = Double.NEGATIVE_INFINITY;
    // No feedback wires: hood/compression positions estimated from the servo commands.
    private CommandedServoModel hoodModel, gapModel;
    // Colour sensor in place of the entry/stage/exit sensors.
    private org.firstinspires.ftc.teamcode.setup.BallColorSensor colorSensor;
    private final ColorEntryTracker colorTracker = ColorEntryTracker.defaults();
    private final ShotDetector shotDetector = ShotDetector.defaults();
    private int loadedCount, countedEntries;
    private boolean unknownBall;
    private double lastEntrySec = Double.NEGATIVE_INFINITY, lastFeederCommand, lastRpmCommand;
    /** Keep the "staged" estimate in step with the coordinator's inventory (call every loop). */
    public void syncLoadedCount(int controlledCount) { loadedCount = Math.max(0, controlledCount); }
    /** Latest colour reading, for telemetry (null without the colour sensor). */
    public String colorStatus() {
        if (colorSensor == null) return null;
        org.firstinspires.ftc.teamcode.scoring.BallColorClassifier.Sample s = colorSensor.last();
        if (!colorSensor.taught()) return "NOT TAUGHT (run Setup 2: Color Sensor Teach)";
        return s == null ? "no reading" : String.format(java.util.Locale.US, "%s | %.0f mm | balls counted %d",
                !colorTracker.entry() ? "empty" : unknownBall ? "UNKNOWN COLOUR (counted as " + settings.unknownBallAs + ")" : String.valueOf(colorTracker.type()),
                s.distanceMm, colorTracker.count());
    }
    public boolean hasFeeder() { return feeder != null; }
    public String launcherStatus() {
        return (feeder == null ? "NO FEEDER: transfer feeds | " : "") + (settings.launcherSetupMeasured ? "hood stops measured" : "HOOD STOPS NOT MEASURED (Setup 3 step 1)") + " | shots: " + settings.shotTableSource;
    }
    public RevRobotIO(HardwareMap map,RobotHardwareConfig.Settings settings,long epochNanos) {
        if(settings==null)throw new IllegalStateException("Hardware configuration undecided");
        settings.validate();this.settings=settings;
        List<HubBulkCache.Hub> hubs=new ArrayList<HubBulkCache.Hub>();
        for(LynxModule module:map.getAll(LynxModule.class)) {
            final LynxModule hub=module;
            hubs.add(new HubBulkCache.Hub() {
                public void setManual() {hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);}
                public void clear() {hub.clearBulkCache();}
            });
        }
        if(hubs.isEmpty())throw new IllegalStateException("Lynx hubs required for MANUAL bulk caching");
        bulk=new HubBulkCache(hubs);bulk.enableManual();
        try {
            if(PedroConstants.LOCALIZER!=PedroConstants.LocalizerKind.PINPOINT)throw new IllegalStateException("Competition adapter requires verified Pinpoint health");
            for(String name:new String[]{PedroConstants.FRONT_LEFT_MOTOR,PedroConstants.BACK_LEFT_MOTOR,
                    PedroConstants.FRONT_RIGHT_MOTOR,PedroConstants.BACK_RIGHT_MOTOR})motor(map,name);
            follower=PedroFactory.create(map);follower.manual(DrivePowers.zero());source=new PedroRobotStateSource(follower);
            if(settings.recoveryDrive!=null) {
                String[] names={PedroConstants.FRONT_LEFT_MOTOR,PedroConstants.BACK_LEFT_MOTOR,PedroConstants.FRONT_RIGHT_MOTOR,PedroConstants.BACK_RIGHT_MOTOR};
                DcMotorSimple.Direction[] directions={PedroConstants.FRONT_LEFT_DIRECTION,PedroConstants.BACK_LEFT_DIRECTION,PedroConstants.FRONT_RIGHT_DIRECTION,PedroConstants.BACK_RIGHT_DIRECTION};
                for(int i=0;i<4;i++)if(!names[i].equals(settings.recoveryDrive.names[i])
                        ||settings.recoveryDrive.reversed[i]!=(directions[i]==DcMotorSimple.Direction.REVERSE))
                    throw new IllegalStateException("Recovery drive must match verified competition motor names/signs");
                recoveryDrive=new RevBasicDrive(map,settings.recoveryDrive,bulk);
            }
            pinpoint=map.get(GoBildaPinpointDriver.class,PedroConstants.PINPOINT_NAME);
            turret=new RevTurretIO(map,settings.turretProfile);
            flywheel=FlywheelPair.map(map,settings.flywheel,settings.flywheel2);flywheel.setPower(0);motors.addAll(flywheel.motors());
            flywheel.setDirection(settings.flywheelReverse?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,settings.flywheelPidf);
            intake=motor(map,settings.intake);transfer=motor(map,settings.transfer);
            // Feeder optional: without it the transfer pushes the staged ball into the flywheel (it already runs during FEED ONE).
            try {feeder=map.get(CRServo.class,settings.feeder);feeder.setPower(0);}catch(RuntimeException noFeeder) {feeder=null;}
            intake.setDirection(settings.intakeReverse?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
            transfer.setDirection(settings.transferReverse?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
            if(feeder!=null)feeder.setDirection(settings.feederReverse?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
            hood=map.get(Servo.class,settings.hood);compression=map.get(Servo.class,settings.compression);
            if(settings.commandedLauncherFeedback()) {
                hoodModel=new CommandedServoModel(settings.hoodServoUnitsPerSec);
                gapModel=new CommandedServoModel(settings.compressionServoUnitsPerSec);
            } else {
                pitchSensor=map.get(AnalogInput.class,settings.pitchSensor);gapSensor=map.get(AnalogInput.class,settings.gapSensor);
                pitchHealth=AnalogVoltageHealth.railsAndRange(settings.pitchFeedback.minInput(),settings.pitchFeedback.maxInput());
                gapHealth=AnalogVoltageHealth.railsAndRange(settings.gapFeedback.minInput(),settings.gapFeedback.maxInput());
            }
            if(!settings.colorInventory()) {
                entry=sensor(map,settings.entrySensor);stage=sensor(map,settings.stageSensor);exit=sensor(map,settings.exitSensor);
                entryDebounce=new BooleanDebouncer(settings.sensorDebounceSec);
                stageDebounce=new BooleanDebouncer(settings.sensorDebounceSec);exitDebounce=new BooleanDebouncer(settings.sensorDebounceSec);
            }
            settings.entryClassifier.initialize(map);
            if(settings.colorInventory()) {
                if(!(settings.entryClassifier instanceof org.firstinspires.ftc.teamcode.setup.BallColorSensor))
                    throw new IllegalStateException("Colour-sensor inventory needs the BallColorSensor classifier");
                colorSensor=(org.firstinspires.ftc.teamcode.setup.BallColorSensor)settings.entryClassifier;
            }
            target=new LimelightTargetSource(map.get(Limelight3A.class,settings.limelight),settings.camera,
                    settings.cameraPipeline,settings.allianceCellIds,settings.cellClassifier);target.start();
            if(settings.pickupPlanningEnabled) {
                HuskyLensPieceObservationSource pieces=new HuskyLensPieceObservationSource(map.get(HuskyLens.class,settings.huskyLens));
                if(!pieces.knock()||!pieces.selectColorRecognition())throw new IllegalStateException("HuskyLens not ready");
                floor=new HuskyLensWorker(pieces,epochNanos);floor.start();
            }
            stop();
        } catch(RuntimeException failure) {close();throw failure;}
    }
    private DcMotor motor(HardwareMap map,String name) {
        DcMotor motor=map.get(DcMotor.class,name);motor.setPower(0);motors.add(motor);
        return motor;
    }
    private static DigitalChannel sensor(HardwareMap map,String name) {
        DigitalChannel sensor=map.get(DigitalChannel.class,name);sensor.setMode(DigitalChannel.Mode.INPUT);return sensor;
    }
    public void setStartingPose(double x,double y,double heading) {
        stop();follower.setPose(new Pose(x,y,heading));source.localizationReset();history.clear();turretHistory.clear();target.reset();
    }
    @Override public Snapshot read(double now,double dt) {
        if(recovering)throw new IllegalStateException("Recovery mode owns drive outputs");
        bulk.beginLoop();
        lastReadNanos=System.nanoTime();
        if(fault)throw new IllegalStateException("Latched hardware fault; reinitialize OpMode");
        if(!TurretEncoderSample.validDt(dt)) {stop();healthy=false;}
        try {follower.update();}catch(RuntimeException failure){fault=true;stop();throw failure;}
        if (now - lastPinpointCheckSec >= 0.25 || !lastPinpointHealthy) {
            lastPinpointHealthy = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            lastPinpointCheckSec = now;
        }
        boolean odometryHealthy = lastPinpointHealthy;
        source.capture(now,odometryHealthy);
        RobotState robot=estimator.update(source,now);
        turret.read(dt);
        double pitch=Double.NaN,gap=Double.NaN,pitchVelocity,gapVelocity;
        if(hoodModel!=null) {
            // Estimated from the servo commands: position and rate through the measured stop maps.
            hoodModel.update(now);gapModel.update(now);
            pitch=settings.pitchFeedback.map(hoodModel.position());
            gap=settings.gapFeedback.map(gapModel.position());
            pitchVelocity=rateThrough(settings.pitchFeedback,hoodModel);
            gapVelocity=rateThrough(settings.gapFeedback,gapModel);
        } else {
            try {
                double pitchVoltage=pitchSensor.getVoltage(),gapVoltage=gapSensor.getVoltage();
                if(pitchHealth.check(pitchVoltage,pitchSensor.getMaxVoltage()).isEmpty())
                    pitch=settings.pitchFeedback.map(pitchVoltage);
                if(gapHealth.check(gapVoltage,gapSensor.getMaxVoltage()).isEmpty())
                    gap=settings.gapFeedback.map(gapVoltage);
            }catch(RuntimeException sensorFailure) {
                pitchHealth.reset();gapHealth.reset();pitchRate.reset();gapRate.reset();
            }
            pitchVelocity=pitchRate.update(pitch,now);
            gapVelocity=gapRate.update(gap,now);
        }
        if(!Double.isFinite(pitch)) {pitchRate.reset();pitchVelocity=Double.NaN;}
        if(!Double.isFinite(gap)) {gapRate.reset();gapVelocity=Double.NaN;}
        launcher=new LauncherFeedback(now,pitch,pitchVelocity,gap,gapVelocity);
        double rpm=Double.NaN;
        try {rpm=flywheel.getVelocity()*60/settings.flywheelTicksPerRev;}catch(RuntimeException sensorFailure) { }
        shotDetector.update(now,lastFeederCommand>0,rpm,lastRpmCommand);
        history.add(robot);
        if(turret.sample.valid)turretHistory.add(now,turret.getAngleRad(),robot.getResetGeneration());
        TargetEstimate aim=null;
        try {aim=target.read(now,history,turretHistory,robot.getResetGeneration());}catch(RuntimeException visionFailure) {target.reset();}
        lastDt=dt;
        List<org.firstinspires.ftc.teamcode.vision.pieces.PieceObservation> floorObs =
                floor==null||!floor.healthy()?Collections.<org.firstinspires.ftc.teamcode.vision.pieces.PieceObservation>emptyList():floor.latest();
        if(settings.entryClassifier instanceof org.firstinspires.ftc.teamcode.vision.pieces.HuskyLensEntryClassifier) {
            ((org.firstinspires.ftc.teamcode.vision.pieces.HuskyLensEntryClassifier)settings.entryClassifier).updateObservations(floorObs);
        }
        boolean entryBlocked=false,staged=false,exited=false,inventoryHealthy=true;
        org.firstinspires.ftc.teamcode.planning.pickup.BallType type=null;
        try {
            if(colorSensor!=null) {
                colorSensor.read();
                colorTracker.update(now,colorSensor.present(),colorSensor.classify());
                if(colorTracker.count()>countedEntries) {countedEntries=colorTracker.count();lastEntrySec=now;}
                entryBlocked=colorTracker.entry();
                type=colorTracker.type();
                // Never fault on a colour it cannot read: count it as the fallback type (shown on the DS).
                if(entryBlocked&&type==null) {type=settings.unknownBallAs;unknownBall=true;}
                else if(!entryBlocked)unknownBall=false;
                // A counted ball reaches the feeder a moment after it passes the sensor.
                // Without a feeder the transfer itself pushes balls into the flywheel, so stop it the moment a
                // ball reaches the sensor: that ball waits there (staged) until FEED ONE.
                staged=feeder==null?(loadedCount>0||entryBlocked)
                        :loadedCount>0&&!entryBlocked&&now-lastEntrySec>=settings.stageDelaySec;
                exited=shotDetector.exit();
                inventoryHealthy=true;   // an untaught sensor reads every ball as the fallback type; it never stops the robot
            } else {
                entryBlocked=entryDebounce.update(entry.getState()!=settings.entryActiveLow,now);
                staged=stageDebounce.update(stage.getState()!=settings.stageActiveLow,now);
                exited=exitDebounce.update(exit.getState()!=settings.exitActiveLow,now);
                type=entryBlocked?settings.entryClassifier.classify():null;
            }
        }catch(RuntimeException sensorFailure) {inventoryHealthy=false;}
        boolean timing=TurretEncoderSample.validDt(dt)&&(System.nanoTime()-lastReadNanos)*1e-9<=.2;
        boolean yaw=Health.yawHealthy(turret.sample.valid,turret.safety.directionFault(),
                !turret.motorFault.isEmpty()&&!turret.safety.directionFault());
        Health health=new Health(!fault&&timing,robot.isFresh(now,.2),yaw,
                Double.isFinite(rpm)&&(hoodModel!=null||Double.isFinite(pitch)&&Double.isFinite(gap)),inventoryHealthy);
        lastHealth=health;
        healthy=health.allHealthy();
        return new Snapshot(robot,now,turret.getAngleRad(),turret.getVelocityRadPerSec(),rpm,health,
                entryBlocked,staged,exited,type,aim,
                floorObs,
                launcher);
    }
    @Override public void write(Command command) {
        double age=(System.nanoTime()-lastReadNanos)*1e-9;
        if(recovering||command==null||!command.enabled||fault||lastHealth==null||!lastHealth.drive||age<0||age>.2
                ||!TurretEncoderSample.validDt(lastDt)) {stop();return;}
        for(double n:new double[]{command.fieldX,command.fieldY,command.turn,command.turretPower,
                command.rpm,command.intake,command.transfer,command.feeder}) {
            if(!Double.isFinite(n)) {fault=true;stop();return;}
        }
        if(command.rpm<0||command.rpm>settings.maxRpm
                ||(!Double.isNaN(command.hood)&&(command.hood<0||command.hood>1||!Double.isFinite(command.hood)))
                ||(!Double.isNaN(command.compression)&&(command.compression<0||command.compression>1||!Double.isFinite(command.compression)))) {
            fault=true;stop();return;
        }
        if(Double.isFinite(command.hood)||Double.isFinite(command.compression)||command.feeder>0) {
            double hoodCommand=settings.launcherGeometry.pitchServo.map(command.pitchRad);
            double gapCommand=settings.launcherGeometry.gapServo.map(command.gapMm);
            if(!Double.isFinite(hoodCommand)||!Double.isFinite(gapCommand)
                    ||Math.abs(command.hood-hoodCommand)>1e-8||Math.abs(command.compression-gapCommand)>1e-8) {
                fault=true;stop();throw new IllegalStateException("Launcher commands outside calibrated physical map");
            }
            if (command.feeder > 0) {
                boolean launcherFeedSafe = launcher != null
                        && launcher.fresh(command.acquiredSec + age, settings.launcherLimits.maxAge)
                        && Double.isFinite(launcher.pitchRad) && Double.isFinite(launcher.pitchVelocity)
                        && Double.isFinite(launcher.gapMm) && Double.isFinite(launcher.gapVelocity)
                        && Math.abs(launcher.pitchRad - command.pitchRad) <= settings.launcherLimits.pitchError
                        && Math.abs(launcher.pitchVelocity) <= settings.launcherLimits.pitchRate
                        && Math.abs(launcher.gapMm - command.gapMm) <= settings.launcherLimits.gapError
                        && Math.abs(launcher.gapVelocity) <= settings.launcherLimits.gapRate;
                if (!launcherFeedSafe) {
                    // Fail-soft: inhibit feeder motor to avoid misfire without killing the OpMode
                    command.feeder = 0;
                    // Without a feeder the transfer is what pushes the ball in, so hold it back too.
                    if (feeder == null) command.transfer = 0;
                }
            }
        }
        try {
            if(!PedroManualDrive.request(follower,clamp(command.fieldX,1),clamp(command.fieldY,1),clamp(command.turn,1)))throw new IllegalStateException("Drive request refused");
            if(lastHealth.yaw) turret.command(command.turretPower,true,true,false);
            else turret.stop();
            if(turret.safety.directionFault()) turret.stop();
            else if(!turret.motorFault.isEmpty())throw new IllegalStateException("Turret write fault");
            flywheel.setVelocity(command.rpm*settings.flywheelTicksPerRev/60);
            intake.setPower(clamp(command.intake,settings.mechanismPowerCap));
            transfer.setPower(clamp(command.transfer,settings.mechanismPowerCap));
            if(feeder!=null)feeder.setPower(clamp(command.feeder,settings.mechanismPowerCap));
            if(Double.isFinite(command.hood)) {hood.setPosition(command.hood);if(hoodModel!=null)hoodModel.command(command.hood);}
            if(Double.isFinite(command.compression)) {compression.setPosition(command.compression);if(gapModel!=null)gapModel.command(command.compression);}
            lastFeederCommand=command.feeder;lastRpmCommand=command.rpm;
        } catch(RuntimeException failure) {fault=true;stop();throw failure;}
    }
    private static double clamp(double power,double cap) {return Math.max(-cap,Math.min(cap,power));}
    /** Physical rate (per second) of an estimated servo moving through a calibrated map. */
    private static double rateThrough(CalibratedAxis axis,CommandedServoModel model) {
        double p=model.position(),v=model.velocity();
        if(!Double.isFinite(p))return Double.NaN;
        if(v==0)return 0;
        double h=0.01*Math.signum(v),a=axis.map(p),b=axis.map(p+h);
        if(!Double.isFinite(b)) {b=a;a=axis.map(p-h);}
        return Double.isFinite(a)&&Double.isFinite(b)?(b-a)/0.01*Math.abs(v):Double.NaN;
    }
    @Override public boolean enterDriveRecovery() {
        stop();
        if(fault||recoveryDrive==null||!recoveryDrive.healthy())return false;
        if(floor!=null)floor.close();
        recovering=true;return true;
    }
    @Override public Snapshot readDriveRecovery(double now,double dt) {
        bulk.beginLoop();
        lastReadNanos=System.nanoTime();lastDt=dt;
        return new Snapshot(RobotState.invalid(now),now,Double.NaN,Double.NaN,Double.NaN,
                new Health(recovering&&!fault&&recoveryDrive!=null&&recoveryDrive.healthy()&&TurretEncoderSample.validDt(dt),false,false,false,false),
                false,false,false,null,null,Collections.emptyList(),null);
    }
    @Override public void writeDriveRecovery(Command command,double dt) {
        double age=(System.nanoTime()-lastReadNanos)*1e-9;
        if(!recovering||fault||recoveryDrive==null||command==null||!command.enabled||age<0||age>.2
                ||command.rpm!=0||command.turretPower!=0||command.intake!=0||command.transfer!=0||command.feeder!=0
                ||!Double.isNaN(command.hood)||!Double.isNaN(command.compression)
                ||!Double.isNaN(command.pitchRad)||!Double.isNaN(command.gapMm)) {stop();return;}
        if(!recoveryDrive.write(command.fieldX,command.fieldY,command.turn,true,dt)) {fault=true;stop();}
    }
    @Override public void stop() {
        // Attempt every independent actuator even if an earlier write failed.
        if(follower!=null)try{follower.manual(DrivePowers.zero());}catch(RuntimeException e){fault=true;}
        for(DcMotor motor:motors)try{motor.setPower(0);}catch(RuntimeException e){fault=true;}
        if(feeder!=null)try{feeder.setPower(0);}catch(RuntimeException e){fault=true;}
        if(turret!=null) {
            turret.stop();
            if(!turret.motorFault.isEmpty()&&!turret.safety.directionFault())fault=true;
        }
        if(recoveryDrive!=null&&!recoveryDrive.stop())fault=true;
    }
    public void close() {stop();if(floor!=null)floor.close();if(target!=null)target.stop();}
}
