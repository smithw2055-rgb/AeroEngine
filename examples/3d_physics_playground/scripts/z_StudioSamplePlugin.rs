// @aero-asset guid=33333333-2222-4000-8000-000000000009
module Playground.EditorPlugins;

import Aero.Engine;

[CustomEditor(target = "Playground::CrateMover")]
public class CrateMoverCustomEditor {
    public string OnInspectorGui() {
        Log("Inspecting Playground::CrateMover via self-hosted plugin");
        return "CrateMoverInspectorOK";
    }
}

public class PlaygroundRingTool {
    [MenuItem(path = "Tools/Spawn Ring", shortcut = "Ctrl+Shift+R", priority = 10)]
    public static int SpawnRing() {
        int ringCount = 8;
        int spawned = 0;
        for (int i = 0; i < ringCount; i = i + 1) {
            spawned = spawned + 1;
        }
        Log("Spawn Ring plugin computed 8 ring placements");
        return spawned;
    }
}
