using System;
using Unity.Mathematics;
using UnityEngine;

public class TestLimbSystem : MonoBehaviour
{
    [SerializeField] private FieldDebugView baseDebugView;
    [SerializeField] private FieldDebugView jacDebugView;
    public GameObject limbPrefab;


    public double[] theta;
    public double[] dtheta;
    public double[] ddtheta;
    //public string tauString;
    //public string worldStrings;
    //public string relativeStrings;

    public double[][,] relativePosesdb;

    public double[][] twists;
    //public string twistsString;

    public double[][] dTwists;

    public double[][] wrenches;

    //public string WorldAxesStrings;


    public double[] tau; 
    public double[][,] worldPoses;
    public double[,] tauJacobian;
    public double[,][,] worldPoseJacobian;

    public int insepctIndex = 0;

    private double[] thetaMod;
    //limb1 definitions
    private static double[,] limb1Home = new double[,]{{ 1, 0, 0, 0 },
                                                       { 0, 1, 0, 0.5 },
                                                       { 0, 0, 1, 1 },
                                                       { 0, 0, 0, 1 }};
    private static double[][] limb1ScrewRot = { new double[]{ 1, 0, 0 },
                                                new double[]{ 0, 1, 0 } };
    private static double[][] limb1ScrewPos = { new double[]{ 0, 0, 1 },
                                                new double[]{ 0, 0, 1 } };

    //limb2 definitions
    private static double[,] limb2Home = new double[,]{{ 1, 0, 0, 0 },
                                                       { 0, 1, 0, 1.5 },
                                                       { 0, 0, 1, 1 },
                                                       { 0, 0, 0, 1 } };
    private static double[][] limb2ScrewRot = { new double[] { 0, 0, 1 } };
    private static double[][] limb2ScrewPos = { new double[] { 0, 1, 1 } };

    //limb3 definitions
    private static double[,] limb3Home = new double[,]{{ 1, 0, 0, 0 },
                                                       { 0, 1, 0, 2.5 },
                                                       { 0, 0, 1, 1 },
                                                       { 0, 0, 0, 1 } };
    private static double[][] limb3ScrewRot = { new double[] { 1, 0, 0 } };
    private static double[][] limb3ScrewPos = { new double[] { 0, 2, 1 } };


    static ConnectedLimbSystem testLimbSys;


    private void Start()
    {
        //Limb limb1 = new Limb("limb1", GameObject.Instantiate(limbPrefab), 1, new double[] { 1.0625f, .125f, 1.0625f }, null, new string[] { "limb2" }, limb1Home, limb1ScrewRot, limb1ScrewPos);
        Limb limb1 = new Limb("limb1", GameObject.Instantiate(limbPrefab), 1, new double[] { 1.0625f, .125f, 1.0625f }, null, null, limb1Home, limb1ScrewRot, limb1ScrewPos);
        Limb limb2 = new Limb("limb2", GameObject.Instantiate(limbPrefab), 1, new double[] { 1.0625f, .125f, 1.0625f }, "limb1", new string[] { "limb3" }, limb2Home, limb2ScrewRot, limb2ScrewPos);
        Limb limb3 = new Limb("limb3", GameObject.Instantiate(limbPrefab), 1, new double[] { 1.0625f, .125f, 1.0625f }, "limb2", null, limb3Home, limb3ScrewRot, limb3ScrewPos);
        Limb[] testLimbs = { limb1 };//, limb2, limb3 };
        testLimbSys = new ConnectedLimbSystem(testLimbs, "test");

        thetaMod = new double[testLimbSys.numInputs];
        theta = new double[testLimbSys.numInputs];
        dtheta = new double[testLimbSys.numInputs];
        ddtheta = new double[testLimbSys.numInputs];

        Debug.Log($"A_0: {SE3.ArrayToString(testLimbSys.limbs[0].BodyScrewAxes[0])}");
        Debug.Log($"A_1: {SE3.ArrayToString(testLimbSys.limbs[0].BodyScrewAxes[1])}");
    }

    void Update()
    {
        //double theta1 = SettingsManager.Getdouble("usertheta1") * math.PI;
        //double theta2 = SettingsManager.Getdouble("usertheta2") * math.PI;
        //double theta3 = SettingsManager.Getdouble("usertheta3") * math.PI;

        //double[] theta = { theta1, theta2, theta3 };

        //Debug.Log("Theta: " + theta.ToString());
        for(int i = 0; i < theta.Length; i++)
        {
            thetaMod[i] = theta[i] * math.PI;
        }

        testLimbSys.OrientGameObjects(thetaMod);
        (tau, worldPoses, tauJacobian, worldPoseJacobian) = testLimbSys.InverseDynamicsInputs(thetaMod, dtheta, ddtheta);

        relativePosesdb = testLimbSys.relativePosesDebug;

        twists = testLimbSys.twistsDebug;

        dTwists = testLimbSys.dTwistsDebug;

        wrenches = testLimbSys.wrenchesDebug;

        //tauString = SE3.ArrayToString(tau);
        //worldStrings = SE3.ArrayToString(worldPoses[0]) + " \n";
        //for(int i = 1; i < worldPoses.Length; i++)
        //{
        //    worldStrings += SE3.ArrayToString(worldPoses[i]) + " \n";
        //}

        //relativeStrings = SE3.ArrayToString(relativePosesdb[0]) + " \n";
        //twistsString = SE3.ArrayToString(twists[0]) + "\n ";
        //WorldAxesStrings = SE3.ArrayToString(testLimbSys.limbWorldScrews[0]) + "\n";
        //for(int i = 1; i < relativePosesdb.Length; i++)
        //{
        //    relativeStrings += SE3.ArrayToString(relativePosesdb[i]) + " \n";
        //    twistsString += SE3.ArrayToString(twists[i]) + "\n ";
        //    WorldAxesStrings += SE3.ArrayToString(testLimbSys.limbWorldScrews[i]) + "\n";
        //}


        switch(insepctIndex)
        {
            case 0:
                baseDebugView.sourceName = "tau";
                baseDebugView.Capture(new double[][] { tau });
                jacDebugView.sourceName = "tauJac";
                jacDebugView.Capture(new double[][,] { tauJacobian });
                break;
            case 1:
                baseDebugView.sourceName = "relativePosesdb";
                baseDebugView.Capture(testLimbSys.relativePosesDebug);
                jacDebugView.sourceName = "relativePosesJacdb";
                jacDebugView.Capture(testLimbSys.relativePosesJacDebug);
                break;
            case 2:
                baseDebugView.sourceName = "worldPoses";
                baseDebugView.Capture(worldPoses);
                jacDebugView.sourceName = "worldPoseJacobian";
                jacDebugView.Capture(worldPoseJacobian);
                break;
            case 3:
                baseDebugView.sourceName = "twistsdb";
                baseDebugView.Capture(testLimbSys.twistsDebug);
                jacDebugView.sourceName = "twistsJacdb";
                jacDebugView.Capture(testLimbSys.twistsJacDebug);
                break;
            case 4:
                baseDebugView.sourceName = "dTwistsdb";
                baseDebugView.Capture(testLimbSys.dTwistsDebug);
                jacDebugView.sourceName = "dTwistsJacdb";
                jacDebugView.Capture(testLimbSys.dTwistsJacDebug);
                break;
            case 5:
                baseDebugView.sourceName = "wrenchesdb";
                baseDebugView.Capture(testLimbSys.wrenchesDebug);
                jacDebugView.sourceName = "wrenchesJacdb";
                jacDebugView.Capture(testLimbSys.wrenchesJacDebug);
                break;
            default:
                break;
        }
    }

}
