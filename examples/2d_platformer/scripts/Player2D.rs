// @aero-asset guid=22222222-1111-4000-8000-000000000003
module Platformer;

import Aero.Engine;

public class Player2D {
    public double MoveSpeed = 4.5;
    public int CoinsCollected = 0;

    public void OnStart() {
        Log("Player2D spawned in PlatformerLevel1");
    }

    public void OnUpdate(double dt) {
        if (IsActionPressed("MoveRight")) {
            TranslateEntity(3, this.MoveSpeed * dt, 0.0, 0.0);
        }
    }

    public void OnValidate() {
        if (this.MoveSpeed < 0.0) {
            this.MoveSpeed = 0.0;
        }
    }
}
