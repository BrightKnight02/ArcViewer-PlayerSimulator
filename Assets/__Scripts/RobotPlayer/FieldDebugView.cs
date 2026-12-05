// AI Generated
// I did not want to try and figure out how to do this myself, and I badly needed it to debug

using System;
using System.Collections.Generic;
using UnityEngine;

[Serializable]
public class DebugBlock
{
    public int row, col;        // outer index (col is 0 when the outer array is 1D)
    public int rows, cols;      // inner dimensions (rows is 1 when the inner array is 1D)
    public bool innerIs1D;
    public bool isNull;         // the inner array was null
    public double[] values;     // row-major
}

public class FieldDebugView : MonoBehaviour
{
    public string sourceName;
    public string sourceType;
    public bool outerIs1D;
    public int outerRows, outerCols;
    public DebugBlock[] blocks;

    // double[,][,]
    public void Capture(double[,][,] a)
    {
        if(a == null) { Clear(); return; }
        Begin("double[,][,]", false, a.GetLength(0), a.GetLength(1));
        var list = new List<DebugBlock>();
        for(int i = 0; i < outerRows; i++)
            for(int j = 0; j < outerCols; j++)
                list.Add(Make2D(i, j, a[i, j]));
        blocks = list.ToArray();
    }

    // double[,][]
    public void Capture(double[,][] a)
    {
        if(a == null) { Clear(); return; }
        Begin("double[,][]", false, a.GetLength(0), a.GetLength(1));
        var list = new List<DebugBlock>();
        for(int i = 0; i < outerRows; i++)
            for(int j = 0; j < outerCols; j++)
                list.Add(Make1D(i, j, a[i, j]));
        blocks = list.ToArray();
    }

    // double[][,]
    public void Capture(double[][,] a)
    {
        if(a == null) { Clear(); return; }
        Begin("double[][,]", true, a.Length, 1);
        var list = new List<DebugBlock>();
        for(int i = 0; i < a.Length; i++)
            list.Add(Make2D(i, 0, a[i]));
        blocks = list.ToArray();
    }

    // double[][]
    public void Capture(double[][] a)
    {
        if(a == null) { Clear(); return; }
        Begin("double[][]", true, a.Length, 1);
        var list = new List<DebugBlock>();
        for(int i = 0; i < a.Length; i++)
            list.Add(Make1D(i, 0, a[i]));
        blocks = list.ToArray();
    }

    public void Clear()
    {
        blocks = new DebugBlock[0];
        sourceType = "(null)";
    }

    private void Begin(string type, bool is1D, int rows, int cols)
    {
        sourceType = type;
        outerIs1D = is1D;
        outerRows = rows;
        outerCols = cols;
    }

    private static DebugBlock Make2D(int row, int col, double[,] m)
    {
        if(m == null)
            return new DebugBlock { row = row, col = col, isNull = true, values = new double[0] };

        int R = m.GetLength(0), C = m.GetLength(1);
        var v = new double[R * C];
        for(int r = 0; r < R; r++)
            for(int c = 0; c < C; c++)
                v[r * C + c] = m[r, c];

        return new DebugBlock { row = row, col = col, rows = R, cols = C, values = v };
    }

    private static DebugBlock Make1D(int row, int col, double[] m)
    {
        if(m == null)
            return new DebugBlock { row = row, col = col, isNull = true, innerIs1D = true, values = new double[0] };

        return new DebugBlock
        {
            row = row, col = col,
            rows = 1, cols = m.Length,
            innerIs1D = true,
            values = (double[])m.Clone()
        };
    }
}