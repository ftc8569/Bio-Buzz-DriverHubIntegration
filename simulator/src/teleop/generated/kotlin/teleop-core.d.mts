export class BioBuzzTeleOpBridge {
  updateShooter(y: boolean, up: boolean, down: boolean): string;
  requestedShooterPower(reverse: boolean, velocityShoot: boolean): number;
  shooterPreset(): number;
  minimumIntakePower(button: boolean, drivePower: number): number;
  intakePower(
    stop: boolean,
    manualPower: number,
    shooterPower: number,
    feedReady: boolean,
    manualBlockerOpen: boolean,
    manualMode: boolean,
    minimumPower: number,
  ): number;
}
