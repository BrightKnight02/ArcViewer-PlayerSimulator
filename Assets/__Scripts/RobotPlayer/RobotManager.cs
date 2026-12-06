using System;
using System.Diagnostics;
using UnityEngine;
using UnityEngine.Rendering.Universal;
using static OptimizationManager;

public class RobotManager : MonoBehaviour
{
    public static ConnectedLimbSystem robotSystem;
    public MapElementList<Note> notes;
    public HumanRenderer humanRenderer;
    public FieldDebugView fieldDebugView;

    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        OptimizationManager.fieldDebugView = fieldDebugView;
        robotSystem = humanRenderer.robotSys;
    }

    // Update is called once per frame
    void FixedUpdate()
    {
        notes = ObjectManager.Instance.noteManager.Objects;
        bool visualizeRobot = SettingsManager.GetBool("robotvis");
        robotSystem.sysObject.SetActive(visualizeRobot);
        if(!OptimizationManager.optRunning && BeatmapManager.CurrentDifficulty.difficultyRank == DifficultyRank.Easy)
        {
            humanRenderer.fileReady = false;
            UnityEngine.Debug.Log("Running Optimization");
            UnityEngine.Debug.Log(robotSystem.numInputs);
            double[] zeroStates = new double[robotSystem.numInputs];
            double[] zeroPos = SE3.MatMulScalar(SE3.MatAdd(robotSystem.jointLowerLimits, robotSystem.jointUpperLimits), 0.5);
            OptimizationManager.FindOptimalTrajectory(2.5, 5, zeroPos, zeroStates, zeroStates, zeroPos, zeroStates, zeroStates);

            // here to debug a call of the optimization cost function
            //double[] zeros = new double[robotSystem.numInputs];
            //OptimizationManager.robotSys = RobotManager.robotSystem;
            //OptimizationManager.optRunning = true;
            //OptiInfoContainer optiInfo = new OptiInfoContainer(ObjectManager.Instance, 2.5, 5, zeros, zeros, zeros, zeros, zeros, zeros);

            //Stopwatch stopwatch = new Stopwatch();
            //TimeSpan ts = stopwatch.Elapsed;

            //stopwatch.Start();
            //robotSys.InverseDynamicsInputs(zeroPos, zeroStates, zeroStates);
            //stopwatch.Stop();

            //string elapsedTime = String.Format("{0:00}:{1:00}:{2:00}.{3:000}",
            //    ts.Hours, ts.Minutes, ts.Seconds,
            //    ts.Milliseconds);
            //UnityEngine.Debug.Log($"Dynamics runtime: " + elapsedTime);



            //stopwatch.Start();
            //OptimizationManager.OptimizerFunction(new double[optiInfo.totalNumStates], new double[optiInfo.noteObjects.Length + 1], new double[optiInfo.noteObjects.Length + 1, optiInfo.totalNumStates], (object)optiInfo);
            //stopwatch.Stop();

            //ts = stopwatch.Elapsed;

            //// Format and display the TimeSpan value.
            //elapsedTime = String.Format("{0:00}:{1:00}:{2:00}.{3:000}",
            //    ts.Hours, ts.Minutes, ts.Seconds,
            //    ts.Milliseconds);
            //UnityEngine.Debug.Log($"Step runtime: " + elapsedTime);

            humanRenderer.fileReady = true;
        }

    }
}
