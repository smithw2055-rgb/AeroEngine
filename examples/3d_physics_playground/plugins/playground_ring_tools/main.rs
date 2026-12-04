// @aero-asset guid=ec817d9f-9ab5-5088-a842-1e00897e7f7e
module Playground.RingTools;

import Aero.Editor;

[CustomEditor(target = "Playground::CrateMover")]
public class CrateMoverInspector {
    public string OnInspectorGui(int entityId) {
        Gizmos.DrawWireBox(0.0, 1.0, 0.0, 1.4, 1.4, 1.4, 0.25, 0.78, 0.96, 0.9);
        Log("Inspecting Playground::CrateMover on entity " + entityId);
        return "CrateMoverInspectorOK";
    }
}

public class PlaygroundRingMenu {
    [MenuItem(path = "Tools/Spawn Ring", shortcut = "Ctrl+Shift+R", priority = 10)]
    public static int SpawnRing() {
        double[] xs = new double[8];
        double[] zs = new double[8];
        xs[0] = 3.2;    zs[0] = 0.0;
        xs[1] = 2.2627; zs[1] = 2.2627;
        xs[2] = 0.0;    zs[2] = 3.2;
        xs[3] = -2.2627; zs[3] = 2.2627;
        xs[4] = -3.2;   zs[4] = 0.0;
        xs[5] = -2.2627; zs[5] = -2.2627;
        xs[6] = 0.0;    zs[6] = -3.2;
        xs[7] = 2.2627; zs[7] = -2.2627;

        for (int i = 0; i < 8; i = i + 1) {
            int id = Scene.CreateEntity("RingCrate_" + i);
            Entity.SetPosition(id, xs[i], 1.2, zs[i]);
            Entity.SetScale(id, 0.6, 0.6, 0.6);
            Component.Add(id, "MeshRenderer3D");
        }

        Log("Spawn Ring plugin spawned 8 ring crates around (0, 1.2, 0)");
        return 8;
    }
}

[EditorPane(id = "playground_ring_pane", title = "Ring Tools", zone = "Right")]
public class PlaygroundRingPane {
    public void OnPaneOpen() {
        Log("PlaygroundRingPane opened");
    }

    public string RenderPane() {
        return "<StackPanel><TextBlock Text=\"Playground Ring Tools\" FontWeight=\"Bold\"/></StackPanel>";
    }
}
