import {
  Unit_instance3vdlo4e4f5ggx as Unit_instance,
  Enum3alwj03lh1n41 as Enum,
  protoOf180f3jzyo7rfj as protoOf,
  initMetadataForClassbxx6q50dy2s7 as initMetadataForClass,
  VOID3gxj6tk5isa35 as VOID,
  roundToInt1ue8x8yshtznx as roundToInt,
  coerceAtMost322komnqp70ag as coerceAtMost,
  coerceAtLeast2bkz8m9ik7hep as coerceAtLeast,
  coerceIn1xblvmyr0tby6 as coerceIn,
  isFinite2t9l5a275mxm6 as isFinite,
  initMetadataForObject1cxne3s9w65el as initMetadataForObject,
} from './kotlin-kotlin-stdlib.mjs';
//region block: imports
//endregion
//region block: pre-declaration
initMetadataForClass(TeleopControlMode, 'TeleopControlMode', VOID, Enum);
initMetadataForClass(DriveIntakeControls, 'DriveIntakeControls', DriveIntakeControls);
initMetadataForClass(ShooterControls, 'ShooterControls', ShooterControls);
initMetadataForObject(FeedControls, 'FeedControls');
initMetadataForClass(BioBuzzTeleOpBridge, 'BioBuzzTeleOpBridge', BioBuzzTeleOpBridge);
//endregion
var TeleopControlMode_MANUAL_POWER_instance;
var TeleopControlMode_VELOCITY_LQR_instance;
var TeleopControlMode_VELOCITY_PID_instance;
var TeleopControlMode_entriesInitialized;
function TeleopControlMode_initEntries() {
  if (TeleopControlMode_entriesInitialized)
    return Unit_instance;
  TeleopControlMode_entriesInitialized = true;
  TeleopControlMode_MANUAL_POWER_instance = new TeleopControlMode('MANUAL_POWER', 0);
  TeleopControlMode_VELOCITY_LQR_instance = new TeleopControlMode('VELOCITY_LQR', 1);
  TeleopControlMode_VELOCITY_PID_instance = new TeleopControlMode('VELOCITY_PID', 2);
}
function TeleopControlMode(name, ordinal) {
  Enum.call(this, name, ordinal);
}
function DriveIntakeControls() {
  this.o_1 = true;
  this.p_1 = false;
}
protoOf(DriveIntakeControls).q = function (button) {
  if (button && !this.p_1)
    this.o_1 = !this.o_1;
  this.p_1 = button;
};
protoOf(DriveIntakeControls).r = function (drivePower) {
  var tmp;
  var tmp_0;
  if (this.o_1) {
    // Inline function 'kotlin.math.abs' call
    tmp_0 = Math.abs(drivePower) > 0.5;
  } else {
    tmp_0 = false;
  }
  if (tmp_0) {
    tmp = 0.45;
  } else {
    tmp = 0.0;
  }
  return tmp;
};
function ShooterControls() {
  this.s_1 = roundToInt(0.72 / 0.005);
  this.t_1 = TeleopControlMode_VELOCITY_LQR_getInstance();
  this.u_1 = false;
  this.v_1 = false;
}
protoOf(ShooterControls).w = function () {
  return this.s_1 * 0.005;
};
protoOf(ShooterControls).x = function (y, up, down) {
  this.t_1 = y ? TeleopControlMode_MANUAL_POWER_getInstance() : TeleopControlMode_VELOCITY_LQR_getInstance();
  if (up && !this.u_1 && !down)
    this.s_1 = coerceAtMost(this.s_1 + 1 | 0, 200);
  if (down && !this.v_1 && !up)
    this.s_1 = coerceAtLeast(this.s_1 - 1 | 0, 0);
  this.u_1 = up;
  this.v_1 = down;
};
protoOf(ShooterControls).y = function (reverse, velocityShoot) {
  return reverse ? -0.8 : this.t_1.equals(TeleopControlMode_MANUAL_POWER_getInstance()) || velocityShoot ? this.w() : 0.0;
};
function FeedControls() {
}
protoOf(FeedControls).z = function (stop, manualPower, shooterPower, preset, mode, feedReady, manualBlockerOpen, minimumPower) {
  if (stop)
    return 0.0;
  var manual = isFinite(manualPower) ? coerceIn(manualPower, -1.0, 1.0) : 0.0;
  if (manual < 0.0)
    return manual;
  var minimum = isFinite(minimumPower) ? coerceIn(minimumPower, 0.0, 1.0) : 0.0;
  if (shooterPower > 0.0) {
    var canFeed = feedReady || (mode.equals(TeleopControlMode_MANUAL_POWER_getInstance()) && manualBlockerOpen);
    if (!canFeed)
      return 0.0;
    // Inline function 'kotlin.comparisons.maxOf' call
    var b = manual > 0.0 ? manual : coerceIn(preset, 0.0, 1.0);
    return Math.max(minimum, b);
  }
  // Inline function 'kotlin.comparisons.maxOf' call
  return Math.max(manual, minimum);
};
var FeedControls_instance;
function FeedControls_getInstance() {
  return FeedControls_instance;
}
function TeleopControlMode_MANUAL_POWER_getInstance() {
  TeleopControlMode_initEntries();
  return TeleopControlMode_MANUAL_POWER_instance;
}
function TeleopControlMode_VELOCITY_LQR_getInstance() {
  TeleopControlMode_initEntries();
  return TeleopControlMode_VELOCITY_LQR_instance;
}
function BioBuzzTeleOpBridge() {
  this.a1_1 = new DriveIntakeControls();
  this.b1_1 = new ShooterControls();
}
protoOf(BioBuzzTeleOpBridge).updateShooter = function (y, up, down) {
  this.b1_1.x(y, up, down);
  return this.b1_1.t_1.a_1;
};
protoOf(BioBuzzTeleOpBridge).requestedShooterPower = function (reverse, velocityShoot) {
  return this.b1_1.y(reverse, velocityShoot);
};
protoOf(BioBuzzTeleOpBridge).shooterPreset = function () {
  return this.b1_1.w();
};
protoOf(BioBuzzTeleOpBridge).minimumIntakePower = function (button, drivePower) {
  this.a1_1.q(button);
  return this.a1_1.r(drivePower);
};
protoOf(BioBuzzTeleOpBridge).intakePower = function (stop, manualPower, shooterPower, feedReady, manualBlockerOpen, manualMode, minimumPower) {
  return FeedControls_instance.z(stop, manualPower, shooterPower, 0.6, manualMode ? TeleopControlMode_MANUAL_POWER_getInstance() : TeleopControlMode_VELOCITY_LQR_getInstance(), feedReady, manualBlockerOpen, minimumPower);
};
//region block: init
FeedControls_instance = new FeedControls();
//endregion
//region block: exports
export {
  BioBuzzTeleOpBridge as BioBuzzTeleOpBridge,
};
//endregion
