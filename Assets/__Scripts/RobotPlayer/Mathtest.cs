using Unity.Mathematics;
using UnityEngine;
using System.Collections.Generic;

public class Mathtest : MonoBehaviour
{
    [Header("Test Inputs")]
    public double[] screw1;
    public double[] screw2;
    public double theta;
    public double[] homePosition;

    [Header("Test Outputs")]
    public string skewedStr;
    public string matrixexpStr;
    public string rotStr;
    public string rotInvStr;
    public string poseInvStr;
    public string bigAdjointStr;
    public string smallAdjointStr;
    public string homeString;
    public string transformedPose;



    void Start()
    {
        screw1 = new double[6];
        screw2 = new double[6];
        homePosition = new double[3];
        List<int> testing = new List<int>();
        Debug.Log(testing.ToArray().Length);
    }

    // Update is called once per frame
    void Update()
    {
        double[,] homePose = SE3.PoseFromPos(homePosition);
        double[,] skewed = SE3.SkewedVector(screw1);
        double[,] matrixexp = SE3.ScrewMatrixExponential(screw1, theta*math.PI);
        double[,] rot = SE3.ExtractPoseRotation(matrixexp);
        double[,] rotInv = SE3.RotationInverse(rot);
        double[,] poseInv = SE3.PoseInverse(matrixexp);
        double[,] bigAdjoint = SE3.AdjointBigSE3(matrixexp);
        double[,] smallAdjoint = SE3.AdjointLittleSE3(screw1);

        skewedStr = SE3.ArrayToString(skewed);
        matrixexpStr = SE3.ArrayToString(matrixexp);
        rotStr = SE3.ArrayToString(rot);
        rotInvStr = SE3.ArrayToString(rotInv);
        poseInvStr = SE3.ArrayToString(poseInv);
        //bigAdjointStr = SE3.ArrayToString(bigAdjoint);
        //smallAdjointStr = SE3.ArrayToString(smallAdjoint);
        homeString = SE3.ArrayToString(SE3.PoseInverse(homePose));
        transformedPose = SE3.ArrayToString(SE3.PoseInverse(SE3.MatMul(matrixexp, SE3.PoseInverse(homePose))));


    }
}
