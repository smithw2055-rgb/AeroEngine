// @aero-asset guid=33333333-2222-4000-8000-000000000003
module Playground;

import Aero.Engine;
import Playground.AI;

public class CrateMover {
    public double Speed = 3.0;
    public int Ticks = 0;
    private EnemyPatrolGraph _fsm;

    public void OnStart() {
        this._fsm = new EnemyPatrolGraph();
        this._fsm.FireTrigger("StartPatrol");
        Log("CrateMover started in state: " + this._fsm.GetState());
    }

    public void OnUpdate(double dt) {
        this.Ticks = this.Ticks + 1;
        TranslateEntity(4, this.Speed * dt, 0.0, 0.0);
    }

    public void OnValidate() {
        if (this.Speed < -100.0) {
            this.Speed = -100.0;
        }
    }
}
