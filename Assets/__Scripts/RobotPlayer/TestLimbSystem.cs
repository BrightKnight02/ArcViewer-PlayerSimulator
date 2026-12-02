using System;
using Unity.Mathematics;
using UnityEngine;

public class TestLimbSystem : MonoBehaviour
{

    public GameObject limbPrefab;


    public double[] theta;
    public double[] dtheta;
    public double[] ddtheta;
    public string tauString;
    public string worldStrings;
    public string relativeStrings;

    public double[][,] relativePosesdb;

    public double[][] twists;
    public string twistsString;

    public double[][] dTwists;

    public double[][] wrenches;

    public string WorldAxesStrings;


    public double[] tau; 
    public double[][,] worldPoses;
    public double[,] tauJacobian;
    public double[,][,] worldPoseJacobian;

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
        Limb limb1 = new Limb("limb1", GameObject.Instantiate(limbPrefab), 1, new double[] { 1.0625f, .125f, 1.0625f }, null, new string[] { "limb2" }, limb1Home, limb1ScrewRot, limb1ScrewPos);
        Limb limb2 = new Limb("limb2", GameObject.Instantiate(limbPrefab), 1, new double[] { 1.0625f, .125f, 1.0625f }, "limb1", new string[] { "limb3" }, limb2Home, limb2ScrewRot, limb2ScrewPos);
        Limb limb3 = new Limb("limb3", GameObject.Instantiate(limbPrefab), 1, new double[] { 1.0625f, .125f, 1.0625f }, "limb2", null, limb3Home, limb3ScrewRot, limb3ScrewPos);
        Limb[] testLimbs = { limb1, limb2, limb3 };
        testLimbSys = new ConnectedLimbSystem(testLimbs, "test");

        thetaMod = new double[testLimbSys.numInputs];
        theta = new double[testLimbSys.numInputs];
        dtheta = new double[testLimbSys.numInputs];
        ddtheta = new double[testLimbSys.numInputs];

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

        relativePosesdb = testLimbSys.relativePosesdb;

        twists = testLimbSys.twistsdb;

        dTwists = testLimbSys.dTwistsdb;

        wrenches = testLimbSys.wrenchesdb;

        tauString = SE3.ArrayToString(tau);
        worldStrings = SE3.ArrayToString(worldPoses[0]) + " \n";
        for(int i = 1; i < worldPoses.Length; i++)
        {
            worldStrings += SE3.ArrayToString(worldPoses[i]) + " \n";
        }
        
        relativeStrings = SE3.ArrayToString(relativePosesdb[0]) + " \n";
        twistsString = SE3.ArrayToString(twists[0]) + "\n ";
        WorldAxesStrings = SE3.ArrayToString(testLimbSys.limbWorldScrews[0]) + "\n";
        for(int i = 1; i < relativePosesdb.Length; i++)
        {
            relativeStrings += SE3.ArrayToString(relativePosesdb[i]) + " \n";
            twistsString += SE3.ArrayToString(twists[i]) + "\n ";
            WorldAxesStrings += SE3.ArrayToString(testLimbSys.limbWorldScrews[i]) + "\n";
        }


    }

}
