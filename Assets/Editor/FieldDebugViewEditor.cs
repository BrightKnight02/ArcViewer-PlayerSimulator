// AI generated
// I did not want to try and figure out how to do this myself, and I badly needed it to debug

using UnityEditor;
using UnityEngine;

[CustomEditor(typeof(FieldDebugView))]
public class FieldDebugViewEditor : Editor
{
    private int selected;
    private Vector2 scroll;
    private bool heatColors = false;
    private bool vectorAsColumn;
    private string format = "F2";

    private const float CellW = 56f;
    private const float CellH = 18f;
    private const float HeaderW = 28f;

    public override bool RequiresConstantRepaint() => Application.isPlaying;

    public override void OnInspectorGUI()
    {
        var view = (FieldDebugView)target;

        if(view.blocks == null || view.blocks.Length == 0)
        {
            EditorGUILayout.HelpBox(
                "No data captured yet. Call Capture() in Play mode.", MessageType.Info);
            return;
        }

        if(view.sourceName.Length > 0)
        {
            EditorGUILayout.LabelField($"Source Name: {view.sourceName}");
        }
        string outerDims = view.outerIs1D
            ? $"{view.outerRows}"
            : $"{view.outerRows} x {view.outerCols}";
        EditorGUILayout.LabelField(view.sourceType, $"outer {outerDims}, {view.blocks.Length} blocks");

        // Block selector
        var names = new string[view.blocks.Length];
        for(int i = 0; i < names.Length; i++)
        {
            var b = view.blocks[i];
            string idx = view.outerIs1D ? $"[{b.row}]" : $"[{b.row},{b.col}]";
            string dims = b.isNull ? "null"
                        : b.innerIs1D ? $"len {b.cols}"
                        : $"{b.rows}x{b.cols}";
            names[i] = $"{idx}  {dims}";
        }
        selected = Mathf.Clamp(selected, 0, names.Length - 1);

        EditorGUILayout.BeginHorizontal();
        if(GUILayout.Button("<", GUILayout.Width(24))) selected = Mathf.Max(0, selected - 1);
        selected = EditorGUILayout.Popup(selected, names);
        if(GUILayout.Button(">", GUILayout.Width(24))) selected = Mathf.Min(names.Length - 1, selected + 1);
        EditorGUILayout.EndHorizontal();

        var block = view.blocks[selected];

        EditorGUILayout.BeginHorizontal();
        heatColors = EditorGUILayout.ToggleLeft("Heat colors", heatColors, GUILayout.Width(100));
        if(block.innerIs1D)
            vectorAsColumn = EditorGUILayout.ToggleLeft("Vertical", vectorAsColumn, GUILayout.Width(70));
        format = EditorGUILayout.TextField("Format", format);
        EditorGUILayout.EndHorizontal();

        if(block.isNull)
        {
            EditorGUILayout.HelpBox("This inner array is null.", MessageType.Warning);
            return;
        }

        DrawGrid(block);
    }

    private void DrawGrid(DebugBlock block)
    {
        if(block.values == null || block.values.Length != block.rows * block.cols) return;

        // For 1D inner arrays, optionally display as a single column
        bool transpose = block.innerIs1D && vectorAsColumn;
        int dispRows = transpose ? block.cols : block.rows;
        int dispCols = transpose ? block.rows : block.cols;

        // Min/max over finite values for coloring
        double min = double.MaxValue, max = double.MinValue;
        foreach(double v in block.values)
        {
            if(double.IsNaN(v) || double.IsInfinity(v)) continue;
            if(v < min) min = v;
            if(v > max) max = v;
        }
        if(min > max) { min = 0; max = 1; }

        var style = new GUIStyle(EditorStyles.label)
        {
            alignment = TextAnchor.MiddleCenter,
            fontSize = 10,
            clipping = TextClipping.Clip
        };
        var headerStyle = new GUIStyle(style) { fontStyle = FontStyle.Bold };

        float height = Mathf.Min(420f, (dispRows + 1) * CellH + 24f);
        scroll = EditorGUILayout.BeginScrollView(scroll, GUILayout.Height(height));

        // Column headers
        Rect headRect = GUILayoutUtility.GetRect(HeaderW + dispCols * CellW, CellH);
        for(int c = 0; c < dispCols; c++)
        {
            var r = new Rect(headRect.x + HeaderW + c * CellW, headRect.y, CellW - 1, CellH - 1);
            GUI.Label(r, c.ToString(), headerStyle);
        }

        // Rows
        for(int row = 0; row < dispRows; row++)
        {
            Rect rowRect = GUILayoutUtility.GetRect(HeaderW + dispCols * CellW, CellH);
            GUI.Label(new Rect(rowRect.x, rowRect.y, HeaderW - 2, CellH - 1),
                      row.ToString(), headerStyle);

            for(int c = 0; c < dispCols; c++)
            {
                // Row-major index; a transposed 1D vector runs down the rows
                int idx = transpose ? row : row * block.cols + c;
                double v = block.values[idx];
                var cell = new Rect(rowRect.x + HeaderW + c * CellW, rowRect.y, CellW - 1, CellH - 1);

                bool bad = double.IsNaN(v) || double.IsInfinity(v);
                Color bg;
                if(bad) bg = Color.magenta;
                else if(heatColors)
                {
                    float t = (max > min) ? (float)((v - min) / (max - min)) : 0.5f;
                    bg = Color.Lerp(new Color(0.15f, 0.25f, 0.6f), new Color(0.9f, 0.4f, 0.15f), t);
                }
                else bg = new Color(0f, 0f, 0f, 0.15f);

                EditorGUI.DrawRect(cell, bg);

                style.normal.textColor = (heatColors || bad) ? Color.white : EditorStyles.label.normal.textColor;
                GUI.Label(cell, new GUIContent(v.ToString(format), v.ToString("R")), style);
            }
        }

        EditorGUILayout.EndScrollView();
    }
}