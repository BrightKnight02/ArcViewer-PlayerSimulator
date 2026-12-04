using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows.Forms;
using Unity.Mathematics;
using Unity.VisualScripting;
using UnityEngine;


public class ConnectedLimbSystem
{
    public Limb root;
    public Limb[] limbs;
    public int numInputs;
    public double[] jointLowerLimits;
    public double[] jointUpperLimits;
    public double[][] limbWorldScrews;
    public double[][] limbBodyScrews;

    public double[][,] relativePosesDebug;
    public double[][,] relativePosesJacDebug;
    
    public double[][] twistsDebug;
    public double[,][] twistsJacDebug;

    public double[][] dTwistsDebug;
    public double[,][] dTwistsJacDebug;

    public double[][] wrenchesDebug;
    public double[,][] wrenchesJacDebug;

    public GameObject sysObject;

    public ConnectedLimbSystem(Limb[] limbs, string name)
    {
        Debug.Log("Constructing Limb System");
        this.numInputs = 0;
        this.sysObject = new GameObject(name);

        // Set up limb tree to have links to other limb objects
        for(int i = 0; i < limbs.Length; i++)
        {
            this.numInputs += limbs[i].numInputs;
            limbs[i].visObject.transform.parent = this.sysObject.transform;

            //Debug.Log("Limb "+ limbs[i].name + " nextLimb Count: " + limbs[i].nextLimbNames.Length.ToString());
            Limb[] nextLimbs = new Limb[limbs[i].nextLimbNames.Length];
            int nextIndexTracker = 0;

            for(int j = 0; j < limbs.Length; j++)
            {
                if(limbs[j].name == limbs[i].prevLimbName)
                {
                    limbs[i].prevLimb = limbs[j];
                }
                else if(limbs[i].nextLimbNames.Contains(limbs[j].name))
                {
                    nextLimbs[nextIndexTracker] = (limbs[j]);
                    nextIndexTracker++;
                }
            }
            limbs[i].nextLimbs = nextLimbs;

            if(limbs[i].prevLimbName == null)
            {
                this.root = limbs[i];
                limbs[i].relLinkPose = SE3.PoseInverse(limbs[i].homePose);
            }
            else
            {
                limbs[i].relLinkPose = SE3.MatMul(SE3.PoseInverse(limbs[i].homePose), limbs[i].prevLimb.homePose);
            }
        }
        Debug.Log("Before calculating offsets");
        DetermineInputOffset(this.root, 0); // I think this should return the total number of inputs
        this.jointUpperLimits = new double[this.numInputs];
        this.jointLowerLimits = new double[this.numInputs];
        this.limbWorldScrews = new double[this.numInputs][];
        this.limbBodyScrews = new double[this.numInputs][];


        this.limbs = limbs; //leaves limbs unordered
        SetupArrays(this.root);
        Debug.Log("Finished limb system construction");
    }

    private int DetermineInputOffset(Limb limb, int currentOffset)
    {
        // recursively step through the limb tree to find the start index of the inputs
        // to all the limbs for a flat input array
        Debug.Log("Finding " + limb.ToString() + " offset");
        limb.inputOffset = currentOffset;
        int offsetChange = limb.numInputs;

        for(int i = 0; i < limb.nextLimbs.Length; i++)
        {
            offsetChange += DetermineInputOffset(limb.nextLimbs[i], currentOffset + offsetChange);
        }
        return offsetChange;
    }

    private void SetupArrays(Limb limb)
    {
        Debug.Log("Setting " + limb.ToString() + " limits");
        for(int i = 0; i < limb.numInputs; i++)
        {
            int writeIndex = limb.inputOffset + i;
            this.jointLowerLimits[writeIndex] = limb.lowerJointLimits[i];
            this.jointUpperLimits[writeIndex] = limb.upperJointLimits[i];
            this.limbWorldScrews[writeIndex] = limb.WorldScrewAxes[i];
            this.limbBodyScrews[writeIndex] = limb.BodyScrewAxes[i];
        }
        for(int i = 0; i < limb.nextLimbs.Length; i++)
        {
            SetupArrays(limb.nextLimbs[i]);
        }
    }

    public void OrientGameObjects(double[] positionVector)
    {
        //Debug.Log(positionVector.ToString());
        PoseWalker(ref positionVector, this.root, SE3.Identity(4));
    }
    private void PoseWalker(ref double[] positionVector, Limb limb, double[,] prevPose)
    {
        double[,] limbPose = SE3.MatMul(limb.RelativePoseFromInput(positionVector), prevPose);
        double[,] worldPose = SE3.PoseInverse(limbPose);

        limb.visObject.transform.position = new float3((float)worldPose[0, 3], (float)worldPose[1, 3], (float)worldPose[2, 3]);
        limb.visObject.transform.rotation = math.quaternion(new float3x3((float)worldPose[0, 0], (float)worldPose[0, 1], (float)worldPose[0, 2],
                                                                         (float)worldPose[1, 0], (float)worldPose[1, 1], (float)worldPose[1, 2],
                                                                         (float)worldPose[2, 0], (float)worldPose[2, 1], (float)worldPose[2, 2]));

        for(int i = 0; i < limb.nextLimbs.Length; i++)
        {
            PoseWalker(ref positionVector, limb.nextLimbs[i], limbPose);
        }
    }
    // -------------------------------------------------------------------------------------
    //                                 THE IMPORTANT THING
    // -------------------------------------------------------------------------------------
    public (double[], double[][,], double[,], double[,][,]) InverseDynamicsInputs(double[] states, double[] velocities, double[] accelerations)
    {
        // calculates the inverse dynamics of a Limb System based on the current joint states and derivatives.
        // impliments the Newton-Euler Inverse Dynamics Algorithm from Modern Robotics by Lynch and Park
        // as seen in section 8.3.2 with modifications for connected open chains.
        // The tree structure caused by connected open chains makes this annoying.

        double[][,] relPoses = new double[states.Length][,];
        double[][,] relPosesJac = new double[states.Length][,]; //1D since J matrix is diagonal
        double[][,] worldPoses = new double[states.Length][,];
        double[,][,] worldPosesJac = new double[states.Length, states.Length][,];


        double[][] twists = new double[states.Length][];
        double[,][] twistsJac = new double[states.Length, states.Length + velocities.Length][];
        double[][] dTwists = new double[states.Length][];
        double[,][] dTwistsJac = new double[states.Length, states.Length + velocities.Length + accelerations.Length][];

        InverseDynamicsForwardStep(this.root, states, velocities, accelerations, ref relPoses, ref relPosesJac, ref twists, ref twistsJac, ref dTwists, ref dTwistsJac);
        CalcWorldPoses(this.root, ref relPoses, ref worldPoses, ref states, ref worldPosesJac); //must be after forward step since relative poses are calculated there

        double[][] wrenches = new double[states.Length][];
        double[,][] wrenchesJac = new double[states.Length, states.Length + velocities.Length + accelerations.Length][];

        InverseDynamicsBackwardStep(this.root, states, velocities, accelerations,
                                                   ref relPoses, ref relPosesJac,
                                                   ref twists, ref twistsJac,
                                                   ref dTwists, ref dTwistsJac,
                                                   ref wrenches, ref wrenchesJac);

        double[] jointInputs = new double[states.Length];
        double[,] jointInputsJac = new double[states.Length, states.Length + velocities.Length + accelerations.Length];
        CalcJointForces(this.root, ref wrenches, ref wrenchesJac, ref jointInputs, ref jointInputsJac);

        this.relativePosesDebug = relPoses;
        this.relativePosesJacDebug = relPosesJac;

        this.twistsDebug = twists;
        this.twistsJacDebug = twistsJac;
        this.dTwistsDebug = dTwists;
        this.dTwistsJacDebug = dTwistsJac;
        this.wrenchesDebug = wrenches;
        this.wrenchesJacDebug = wrenchesJac;

        return (jointInputs, worldPoses, jointInputsJac, worldPosesJac);

    }
    private void InverseDynamicsForwardStep(Limb limb, double[] states, double[] velocities, double[] accelerations,
                                            ref double[][,] relPoses, ref double[][,] relPosesJac,
                                            ref double[][] twists, ref double[,][] twistsJac,
                                            ref double[][] dTwists, ref double[,][] dTwistsJac)
    {
        // used for unpacking
        double[] tempTwist;

        double[] prevTwist;
        double[] prevDTwist;
        double[][] prevTwistJac = new double[states.Length + velocities.Length][];
        double[][] prevDTwistJac = new double[states.Length + velocities.Length + accelerations.Length][];

        for(int inputIndex = 0; inputIndex < limb.numInputs; inputIndex++)
        {
            int writeIndex = inputIndex + limb.inputOffset;
            // T_{i, i-1} = exp(-[A_i] \theta_i) * M_{i, i-1}
            relPoses[writeIndex] = SE3.ScrewMatrixExponential(SE3.MatMulScalar(limb.BodyScrewAxes[inputIndex], -1.0), states[writeIndex]);

            double[,] rot = SE3.ExtractPoseRotation(relPoses[writeIndex]);
            double[,] omegaSkewed = SE3.SkewedVector(new double[] { -limb.BodyScrewAxes[inputIndex][0], -limb.BodyScrewAxes[inputIndex][1], -limb.BodyScrewAxes[inputIndex][2] });
            double[,] rotDerivative = SE3.MatAdd(SE3.MatMulScalar(omegaSkewed, math.cos(states[writeIndex])),
                                                 SE3.MatMulScalar(SE3.MatMul(omegaSkewed, omegaSkewed), math.sin(states[writeIndex])));

            relPosesJac[writeIndex] = SE3.PoseFromRotAndPos(rotDerivative, SE3.MatMul(rot, new double[] { -limb.BodyScrewAxes[inputIndex][3], -limb.BodyScrewAxes[inputIndex][4], -limb.BodyScrewAxes[inputIndex][5] }));
            relPosesJac[writeIndex][3, 3] = 0;
            if(inputIndex == 0)
            {
                relPoses[writeIndex] = SE3.MatMul(relPoses[writeIndex], limb.relLinkPose);
                relPosesJac[writeIndex] = SE3.MatMul(relPosesJac[writeIndex], limb.relLinkPose);
            }
            // the pose calculations is technically repeated code from Limb but I don't care. I can't get all the poses easily from how that function is defined.

            // selecting the correct V_{i-1} and \dot V_{i-1} values
            if(inputIndex == 0)
            {
                if(writeIndex == 0)
                {
                    prevTwist = new double[6];
                    prevDTwist = new double[6];
                    prevDTwist[4] = -9.81;

                    for(int i = 0; i < prevTwistJac.Length; i++)
                    {
                        prevTwistJac[i] = new double[6];
                    }
                    for(int i = 0; i < prevDTwistJac.Length; i++)
                    {
                        prevDTwistJac[i] = new double[6];
                    }

                }
                else
                {
                    int prevLimbIndex = limb.prevLimb.inputOffset + limb.prevLimb.numInputs - 1;
                    prevTwist = twists[prevLimbIndex];
                    prevDTwist = dTwists[prevLimbIndex];

                    for(int j = 0; j < prevTwistJac.Length; j++)
                    {
                        prevTwistJac[j] = twistsJac[prevLimbIndex, j];
                    }
                    for(int j = 0; j < prevDTwistJac.Length; j++)
                    {
                        //Debug.Log($"j: {j}, prevLimbIndex: {prevLimbIndex}");
                        prevDTwistJac[j] = dTwistsJac[prevLimbIndex, j];
                    }

                }
            }
            else
            {
                int prevWrite = writeIndex - 1;
                prevTwist = twists[prevWrite];
                prevDTwist = dTwists[prevWrite];
                for(int i = 0; i < prevTwistJac.Length; i++)
                {
                    prevTwistJac[i] = twistsJac[prevWrite, i];
                }
                for(int j = 0; j < prevDTwistJac.Length; j++)
                {
                    prevDTwistJac[j] = dTwistsJac[prevWrite, j];
                }
            }

            double[,] poseBigAdjoint = SE3.AdjointBigSE3(relPoses[writeIndex]);
            double[,] dPoseBigAdjoint = BigAdjointThetaDerivative(relPoses[writeIndex], relPosesJac[writeIndex]);
            // V_i = Ad_{T_{i, i-1}}(V_{i-1}) + A_i * \dot\theta
            tempTwist = SE3.MatMul(poseBigAdjoint, prevTwist);
            twists[writeIndex] = SE3.MatAdd(SE3.MatMulScalar(limb.BodyScrewAxes[inputIndex], velocities[writeIndex]), tempTwist);

            // \dot V_i = Ad_{T_{i, i-1}}(\dot V_{i-1}) + ad_{V_i}(A_i) * \dot\theta + A_i * \ddot\theta
            //Debug.Log($"WriteIndex: {writeIndex}");
            double[,] twistLittleAdjoint = SE3.AdjointLittleSE3(twists[writeIndex]);
            dTwists[writeIndex] = SE3.MatMul(poseBigAdjoint, prevDTwist);
            tempTwist = SE3.MatMulScalar(SE3.MatMul(twistLittleAdjoint, limb.BodyScrewAxes[inputIndex]), velocities[writeIndex]);
            dTwists[writeIndex] = SE3.MatAdd(dTwists[writeIndex], tempTwist);
            dTwists[writeIndex] = SE3.MatAdd(dTwists[writeIndex], SE3.MatMulScalar(limb.BodyScrewAxes[inputIndex], accelerations[writeIndex]));

            // can do all twist jacs in one pass
            for(int j = 0; j < states.Length; j++)
            {
                if(j > writeIndex)//after the write index all should be zero
                {
                    twistsJac[writeIndex, j] = SE3.zero6;
                    twistsJac[writeIndex, states.Length + j] = SE3.zero6;
                    dTwistsJac[writeIndex, j] = SE3.zero6;
                    dTwistsJac[writeIndex, states.Length + j] = SE3.zero6;
                    dTwistsJac[writeIndex, states.Length + velocities.Length + j] = SE3.zero6;
                }
                else
                {
                    twistsJac[writeIndex, j] = SE3.MatMul(poseBigAdjoint, prevTwistJac[j]);
                    twistsJac[writeIndex, states.Length + j] = SE3.MatMul(poseBigAdjoint, prevTwistJac[states.Length + j]);

                    if(j == writeIndex)
                    {
                        twistsJac[writeIndex, j] = SE3.MatAdd(twistsJac[writeIndex, j],
                                                                    SE3.MatMul(dPoseBigAdjoint, prevTwist));
                        twistsJac[writeIndex, states.Length + j] = SE3.MatAdd(twistsJac[writeIndex, states.Length + j], limb.BodyScrewAxes[inputIndex]);
                    }
                    dTwistsJac[writeIndex, j] = SE3.MatAdd(SE3.MatMul(poseBigAdjoint, prevDTwistJac[j]),
                                                           SE3.MatMul(SE3.AdjointLittleSE3(twistsJac[writeIndex, j]), SE3.MatMulScalar(limb.BodyScrewAxes[inputIndex], velocities[writeIndex])));
                    dTwistsJac[writeIndex, states.Length + j] = SE3.MatAdd(SE3.MatMul(poseBigAdjoint, prevDTwistJac[states.Length + j]),
                                                                           SE3.MatMul(SE3.AdjointLittleSE3(twistsJac[writeIndex, j+states.Length]), SE3.MatMulScalar(limb.BodyScrewAxes[inputIndex], velocities[writeIndex])));
                    dTwistsJac[writeIndex, states.Length + velocities.Length + j] = SE3.MatMul(poseBigAdjoint, prevDTwistJac[states.Length + velocities.Length + j]);
                    if(j == writeIndex)
                    {
                        dTwistsJac[writeIndex, j] = SE3.MatAdd(dTwistsJac[writeIndex, j],
                                                               SE3.MatMul(dPoseBigAdjoint, prevDTwist));
                        dTwistsJac[writeIndex, states.Length + j] = SE3.MatAdd(dTwistsJac[writeIndex, states.Length + j], SE3.MatMul(twistLittleAdjoint, limb.BodyScrewAxes[inputIndex]));
                        dTwistsJac[writeIndex, states.Length + velocities.Length + j] = SE3.MatAdd(dTwistsJac[writeIndex, states.Length + velocities.Length + j], limb.BodyScrewAxes[inputIndex]);
                    }
                }
            }
        }
        for(int i = 0; i < limb.nextLimbs.Length; i++)
        {
            InverseDynamicsForwardStep(limb.nextLimbs[i], states, velocities, accelerations, ref relPoses, ref relPosesJac, ref twists, ref twistsJac, ref dTwists, ref dTwistsJac);
        }
    }

    private double[,] BigAdjointThetaDerivative(double[,] pose, double[,] dpose)
    {
        double[,] rot = SE3.ExtractPoseRotation(pose);
        double[,] drot = SE3.ExtractPoseRotation(dpose);
        double[,] skewedPos = SE3.SkewedVector(SE3.ExtractPosePos(pose));
        double[,] dSkewedPos = SE3.SkewedVector(SE3.ExtractPosePos(dpose));

        double[,] lowerLeftMatrix = SE3.MatAdd(SE3.MatMul(dSkewedPos, rot), SE3.MatMul(skewedPos, drot));

        double[][,] row1 = new double[][,] { drot, null };
        double[][,] row2 = new double[][,] { lowerLeftMatrix, drot };

        return SE3.BlockMatrix(new double[][][,] { row1, row2 });
    }

    private void InverseDynamicsBackwardStep(Limb limb, double[] states, double[] velocities, double[] accelerations,
                                            ref double[][,] relativePoses, ref double[][,] relativePosesJac, ref double[][] twists, ref double[,][] twistsJac,
                                            ref double[][] dTwists, ref double[,][] dTwistsJac, ref double[][] wrenches, ref double[,][] wrenchesJac)
    {
        // sets the elements of wrenchMoments and wrenchForces corresponding to limb


        // used for unpacking
        double[] tempWrench;

        for(int inputIndex = limb.numInputs - 1; inputIndex > -1; inputIndex--)
        {
            int writeIndex = inputIndex + limb.inputOffset;

            // Only do inertia calculations
            if(inputIndex == limb.numInputs - 1)
            {

                // F_i = sum(Ad_{T_{next, i}^T F_{next}) + G_i \dot V_i - ad_{V_i}^T (G_i V_i)
                double[,] littleAdjointT = SE3.AdjointTransposeLittleSE3(twists[writeIndex]);

                wrenches[writeIndex] = SE3.MatMul(limb.inertialTensor, dTwists[writeIndex]); // G_i \dot V_i

                tempWrench = SE3.MatMulScalar(SE3.MatMul(littleAdjointT, SE3.MatMul(limb.inertialTensor, twists[writeIndex])), -1.0); //- ad_{V_i}^T (G_i V_i)
                wrenches[writeIndex] = SE3.MatAdd(tempWrench, wrenches[writeIndex]);
                for(int j = 0; j < states.Length; j++)
                {
                    wrenchesJac[writeIndex, j] = SE3.MatAdd(SE3.MatMul(limb.inertialTensor, dTwistsJac[writeIndex, j]), //G_i \frac{d \dot V_i}{d theta_j}
                                                            SE3.MatMul(SE3.AdjointTransposeLittleSE3(twistsJac[writeIndex, j]), SE3.MatMul(limb.inertialTensor, SE3.MatMulScalar(twists[writeIndex], -1.0)))); // -\frac{d}{d theta_j} [ad_{V_i}^T] G_i V_i
                    wrenchesJac[writeIndex, j] = SE3.MatAdd(wrenchesJac[writeIndex, j], SE3.MatMul(littleAdjointT, SE3.MatMul(limb.inertialTensor, SE3.MatMulScalar(twistsJac[writeIndex, j], -1.0)))); // -[ad_{V_i}^T] G_i \frac{d}{d theta_j} V_i

                    wrenchesJac[writeIndex, j + states.Length] = SE3.MatAdd(SE3.MatMul(limb.inertialTensor, dTwistsJac[writeIndex, j + states.Length]), // G_i \frac{d}{d \dot theta_j} \dot V_i
                                                            SE3.MatMul(SE3.AdjointTransposeLittleSE3(twistsJac[writeIndex, j + states.Length]), SE3.MatMul(limb.inertialTensor, SE3.MatMulScalar(twists[writeIndex], -1.0)))); // -\frac{d}{d \dot theta_j} [ad_{V_i}^T] G_i V_i
                    wrenchesJac[writeIndex, j + states.Length] = SE3.MatAdd(wrenchesJac[writeIndex, j + states.Length], SE3.MatMul(littleAdjointT, SE3.MatMul(limb.inertialTensor, SE3.MatMulScalar(twistsJac[writeIndex, j + states.Length], -1.0)))); // -[ad_{V_i}^T] G_i \frac{d}{d \dot theta_j} V_i

                    wrenchesJac[writeIndex, j + states.Length + velocities.Length] = SE3.MatMul(limb.inertialTensor, dTwistsJac[writeIndex, j + states.Length + velocities.Length]); //G_i \frac{d}{d \ddot theta_j} \dot V_i
                }

                //sum of nexts
                for(int outputIndex = 0; outputIndex < limb.nextLimbs.Length; outputIndex++)
                {
                    if(limb.nextLimbs.Length != 0)
                    {
                        int nextLimbIndex = limb.nextLimbs[outputIndex].inputOffset;
                        // calculates the wrench of nextLimb[outputIndex] before adding
                        // its contribution to the wrench of this limb
                        InverseDynamicsBackwardStep(limb.nextLimbs[outputIndex], states, velocities, accelerations,
                                                ref relativePoses, ref relativePosesJac, ref twists, ref twistsJac,
                                                ref dTwists, ref dTwistsJac, ref wrenches, ref wrenchesJac);

                        //sum(Ad_{T_{next, i}^T F_{next})
                        double[,] bigAdjointT = SE3.AdjointTransposeBigSE3(relativePoses[nextLimbIndex]);
                        tempWrench = SE3.MatMul(bigAdjointT, wrenches[nextLimbIndex]);
                        wrenches[writeIndex] = SE3.MatAdd(wrenches[writeIndex], tempWrench);
                        for(int j = 0; j < states.Length; j++)
                        {
                            wrenchesJac[writeIndex, j] = SE3.MatAdd(wrenchesJac[writeIndex, j], SE3.MatMul(bigAdjointT, wrenchesJac[nextLimbIndex, j]));
                            if(j == writeIndex)
                            {
                                double[,] dBigAdjoint = BigAdjointThetaDerivative(relativePoses[nextLimbIndex], relativePosesJac[nextLimbIndex]);
                                wrenchesJac[writeIndex, j] = SE3.MatAdd(wrenchesJac[writeIndex, j], SE3.MatMul(dBigAdjoint, wrenches[nextLimbIndex]));
                            }

                            wrenchesJac[writeIndex, j + states.Length] = SE3.MatAdd(wrenchesJac[writeIndex, j + states.Length], SE3.MatMul(bigAdjointT, wrenchesJac[nextLimbIndex, j + states.Length]));
                            wrenchesJac[writeIndex, j + states.Length + velocities.Length] = SE3.MatAdd(wrenchesJac[writeIndex, j + states.Length + velocities.Length], SE3.MatMul(bigAdjointT, wrenchesJac[nextLimbIndex, j + states.Length + velocities.Length]));
                        }
                    }
                }
            }
            else
            {
                // sublinks for a limb have no inertial components, so only the component from the link upstream contributes
                double[,] bigAdjoint = SE3.AdjointTransposeBigSE3(relativePoses[writeIndex + 1]);
                wrenches[writeIndex] = SE3.MatMul(bigAdjoint, wrenches[writeIndex + 1]);
                for(int j = 0; j < states.Length; j++)
                {
                    wrenchesJac[writeIndex, j] = SE3.MatMul(bigAdjoint, wrenchesJac[writeIndex + 1, j]);
                    wrenchesJac[writeIndex, j + states.Length] = SE3.MatMul(bigAdjoint, wrenchesJac[writeIndex + 1, j + states.Length]);
                    wrenchesJac[writeIndex, j + states.Length + velocities.Length] = SE3.MatMul(bigAdjoint, wrenchesJac[writeIndex + 1, j + states.Length + velocities.Length]);
                    if(j == writeIndex)
                    {
                        double[,] dBigAdjoint = BigAdjointThetaDerivative(relativePoses[writeIndex + 1], relativePosesJac[writeIndex + 1]);
                        wrenchesJac[writeIndex, j] = SE3.MatAdd(SE3.MatMul(dBigAdjoint, wrenches[writeIndex + 1]), wrenchesJac[writeIndex, j]);
                    }
                }
            }
        }
    }

    private void CalcJointForces(Limb limb, ref double[][] wrenches, ref double[,][] wrenchesJac, ref double[] jointInputs, ref double[,] jointInputsJac)
    {
        for(int i = 0; i < limb.numInputs; i++)
        {
            int writeIndex = limb.inputOffset + i;
            jointInputs[writeIndex] = SE3.Dot(limb.BodyScrewAxes[i], wrenches[writeIndex]);
            for(int j = 0; j < this.numInputs * 3; j++)
            {
                //Debug.Log($"writing input jac [{writeIndex}, {j}]");
                jointInputsJac[writeIndex, j] = SE3.Dot(limb.BodyScrewAxes[i], wrenchesJac[writeIndex, j]);
            }
        }
        for(int i = 0; i < limb.nextLimbs.Length; i++)
        {
            CalcJointForces(limb.nextLimbs[i], ref wrenches, ref wrenchesJac, ref jointInputs, ref jointInputsJac);
        }
    }
    private void CalcWorldPoses(Limb limb, ref double[][,] relativePoses, ref double[][,] worldPoses, ref double[] theta, ref double[,][,] worldPosesJacobian)
    {
        double[,] relPoseInv = SE3.PoseInverse(relativePoses[limb.inputOffset]);
        //Debug.Log($"Running {limb.name} CalcWorldPoses");
        if(limb.inputOffset == 0)
        {
            worldPoses[0] = relPoseInv;

        }
        else
        {
            worldPoses[limb.inputOffset] = SE3.MatMul(worldPoses[limb.prevLimb.inputOffset + limb.prevLimb.numInputs - 1], relPoseInv);
        }
        for(int i = 1; i < limb.numInputs; i++)
        {
            worldPoses[limb.inputOffset + i] = SE3.MatMul(worldPoses[limb.inputOffset - 1 + i], SE3.PoseInverse(relativePoses[limb.inputOffset + i]));
        }


        for(int i = 0; i < limb.numInputs; i++)
        {
            Limb limbRef = limb.prevLimb;
            if(i == 0)
            {
                if(limb.prevLimb == null)
                {
                    // corresponds to the entry at [0, 0], which is of the form: M_{1, 0}^{-1} [A_0] e^{[A_0] \theta_0}
                    // M_{n, n-1}^{-1} [A_n] e^{[A_n] \theta_n}
                    worldPosesJacobian[limb.inputOffset, limb.inputOffset] = SE3.MatMul(SE3.PoseInverse(limb.homePose),
                                                                                        SE3.MatMul(SE3.SkewedVector(limb.BodyScrewAxes[0]),
                                                                                                   SE3.ScrewMatrixExponential(limb.BodyScrewAxes[0], theta[limb.inputOffset])));
                }
                else
                {
                    // entries on the diagonal for the first input are special since they reference the pose of the previous limb
                    // T_{0 n-1} M_{n, n-1}^{-1} [A_n] e^{[A_n] \theta_n}
                    worldPosesJacobian[limb.inputOffset, limb.inputOffset] = SE3.MatMul(worldPoses[limb.prevLimb.inputOffset + limb.prevLimb.numInputs - 1],
                                                                                 SE3.MatMul(SE3.PoseInverse(limb.homePose),
                                                                                    SE3.MatMul(SE3.SkewedVector(limb.BodyScrewAxes[0]),
                                                                                         SE3.ScrewMatrixExponential(limb.BodyScrewAxes[0], theta[limb.inputOffset]))));
                }

                while(null != limbRef)
                {
                    for(int limbIndex = 0; limbIndex < limbRef.numInputs; limbIndex++)
                    {
                        worldPosesJacobian[limb.inputOffset, limbRef.inputOffset + limbIndex] = SE3.MatMul(worldPosesJacobian[limbRef.inputOffset + limbRef.numInputs - 1, 
                                                                                                                              limbRef.inputOffset + limbIndex], 
                                                                                                           relPoseInv);
                    }
                    limbRef = limbRef.prevLimb;
                }
            }
            else
            {
                int stateIndex = limb.inputOffset + i;
                // for inputs after the first, M_{n, n-1} = Identity(4), so diagonal elements are of the form T_{0 n-1} [A_n] e^{[A_n] \theta_n}
                worldPosesJacobian[stateIndex, stateIndex] = SE3.MatMul(worldPoses[stateIndex - 1],
                                                                                     SE3.MatMul(SE3.SkewedVector(limb.BodyScrewAxes[i]),
                                                                                         SE3.ScrewMatrixExponential(limb.BodyScrewAxes[i], theta[stateIndex])));

                // handling the previous inputs for a limb
                // in a limb, the relative poses is an identity matrix
                for(int prevInputsIndex = 0; prevInputsIndex < i; prevInputsIndex++)
                {
                    //Debug.Log($"WorldPosesJac [{stateIndex}, {limb.inputOffset + prevInputsIndex}] calculation");
                    worldPosesJacobian[stateIndex, limb.inputOffset + prevInputsIndex] = worldPosesJacobian[stateIndex - 1, limb.inputOffset + prevInputsIndex];
                }
                
                while(null != limbRef)
                {
                    for(int limbIndex = 0; limbIndex < limbRef.numInputs; limbIndex++)
                    {
                        worldPosesJacobian[stateIndex, limbRef.inputOffset + limbIndex] = SE3.MatMul(worldPosesJacobian[stateIndex - 1, limbRef.inputOffset + limbIndex],
                                                                                                           relPoseInv);
                    }
                    limbRef = limbRef.prevLimb;
                }
            }
            

            //populating unfilled indecies with 0
            for(int j = 0; j < worldPosesJacobian.GetLength(0); j++)
            {
                if(worldPosesJacobian[limb.inputOffset+i, j] == null)
                {
                    //Debug.Log($"Filling worldPoses[{limb.inputOffset+i}, {j}] with 0 4x4");
                    worldPosesJacobian[limb.inputOffset+i, j] = SE3.zero4x4;
                }
            }
        }

        for(int i = 0; i < limb.nextLimbs.Length; i++)
        {
            CalcWorldPoses(limb.nextLimbs[i], ref relativePoses, ref worldPoses, ref theta, ref worldPosesJacobian);
        }
    }
    public Limb FindLimbByName(string target)
    {
        Limb found = FindLimbByName(this.root, target);
        if(!found.IsUnityNull())
        {
            return found;
        }
        else
        {
            //Debug.LogException(new NullReferenceException($"Limb by name {target} not found"));
            return null;
        }
    }
    private Limb FindLimbByName(Limb limb, string target)
    {
        //Debug.Log($"recursing to {limb.name}");
        if(target == limb.name)
        {
            return limb;
        }
        else if(limb.nextLimbs.Length == 0)
        {
            //Debug.Log($"exiting search down {limb.name} path");
            return null;
        }
        else
        {
            Limb holder;
            for(int i = 0; i < limb.nextLimbs.Length; i++)
            {
                holder = FindLimbByName(limb.nextLimbs[i], target);
                if(!holder.IsUnityNull())
                {
                    if(holder.name == target)
                    {
                        Debug.Log($"{target} found");
                        return holder;
                    }
                }
            }
            return null;
        }

    }
}

public class Limb
{
    // class to represent limbs as they have many inputs and controlled degrees of freedom

    public string name;
    public GameObject visObject;
    public double mass;
    public double[,] inertia; // inertia tensor of the limb
    public double[,] inertialTensor; //[[mI, 0], [0, inertia]]
    public int numInputs;
    public double[] lowerJointLimits;
    public double[] upperJointLimits;
    public int inputOffset;

    public string prevLimbName;
    public string[] nextLimbNames;
    // these are instantiated by an instance of ConnectedLimbSystem
    public Limb prevLimb;
    public Limb[] nextLimbs;

    public double[,] homePose; // SE(3) matrix representing the link COM frame in base frame with all joint angles = 0

    // SE(3) matrix representing the previous link frame in the current link frame with all joint angles = 0
    // represents M_{i. i-1} from "Modern Robotics: Mechanics, Planning, and Control" by  Kevin M. Lynch and Frank Chongwoo Park
    public double[,] relLinkPose;
    public double[][] WorldScrewAxes; // 6x1 vectors in base frame representing the rotation axes for inputs at home
    public double[][] BodyScrewAxes; // 6x1 vectors in link frame representing the rotation axes for inputs at home

    public Limb(string name, GameObject visObject, double limbMass, double[] limbInertia,
        string prevLimbName, string[] nextLimbNames, double[,] homePose,
        double[][] screwRotAxes, double[][] screwPivotPoints,
        double[] lowerJointLimits = null, double[] upperJointLimits = null)
    {
        this.name = name;
        this.numInputs = screwRotAxes.Length;
        this.lowerJointLimits = new double[this.numInputs];
        if(lowerJointLimits == null)
        {
            for(int i = 0; i < this.numInputs; i++)
            {
                this.lowerJointLimits[i] = -math.INFINITY;
            }
        }
        else
        {
            for(int i = 0; i < this.numInputs; i++)
            {
                this.lowerJointLimits[i] = lowerJointLimits[i];
            }
        }
        this.upperJointLimits = new double[this.numInputs];
        if(upperJointLimits == null)
        {
            for(int i = 0; i < this.numInputs; i++)
            {
                this.upperJointLimits[i] = -math.INFINITY;
            }
        }
        else
        {
            for(int i = 0; i < this.numInputs; i++)
            {
                this.upperJointLimits[i] = upperJointLimits[i];
            }
        }
        this.visObject = visObject;
        this.mass = limbMass;
        this.inertia = new double[,]{{limbInertia[0], 0, 0, },
                                     { 0, limbInertia[1], 0, },
                                     { 0, 0, limbInertia[2] }};
        this.inertialTensor = SE3.BlockMatrix(new double[][][,] { new double[][,]{ this.inertia, null},
                                                                  new double[][,]{ null, SE3.MatMulScalar(SE3.Identity(3), limbMass)}});

        this.prevLimbName = prevLimbName;
        if(nextLimbNames == null)
        {
            Debug.Log("Null nextlimbs");
            this.nextLimbNames = new string[] { };
        }
        else
        {
            this.nextLimbNames = nextLimbNames;
        }

        if(homePose.GetLength(0) != homePose.GetLength(1) || homePose.GetLength(0) != 4)
        {
            throw new ArgumentOutOfRangeException($"Incorrectly shaped home pose passed to {name}.");
        }
        else
        {
            this.homePose = homePose;
        }

        this.WorldScrewAxes = new double[numInputs][];
        for(int i = 0; i < numInputs; i++)
        {
            this.WorldScrewAxes[i] = new double[6];
            this.WorldScrewAxes[i][0] = screwRotAxes[i][0];
            this.WorldScrewAxes[i][1] = screwRotAxes[i][1];
            this.WorldScrewAxes[i][2] = screwRotAxes[i][2];

            if(screwRotAxes[i][0] == 0 && screwRotAxes[i][1] == 0 && screwRotAxes[i][2] == 0)
            {
                this.WorldScrewAxes[i][3] = screwPivotPoints[i][0];
                this.WorldScrewAxes[i][4] = screwPivotPoints[i][1];
                this.WorldScrewAxes[i][5] = screwPivotPoints[i][2];
            }
            else
            {
                double[] temp = SE3.MatMul(SE3.SkewedVector(SE3.MatMulScalar(screwRotAxes[i], -1.0)), screwPivotPoints[i]);
                this.WorldScrewAxes[i][3] = temp[0];
                this.WorldScrewAxes[i][4] = temp[1];
                this.WorldScrewAxes[i][5] = temp[2];
            }
        }

        this.BodyScrewAxes = new double[numInputs][];


        for(int i = 0; i < numInputs; i++)
        {
            this.BodyScrewAxes[i] = SE3.MatMul(SE3.AdjointBigSE3(SE3.PoseInverse(homePose)), this.WorldScrewAxes[i]);
        }

    }
    public double[,] RelativePoseFromInput(double[] positionsVector)
    {
        // gives the transform from the this limb to the previous limb with rotations
        double[,] output = SE3.Identity(4);
        for(int i = 0; i < this.numInputs; i++)
        {
            output = SE3.MatMul(SE3.ScrewMatrixExponential(SE3.MatMulScalar(this.BodyScrewAxes[i], -1.0), positionsVector[this.inputOffset + i]), output);
        }
        return SE3.MatMul(output, this.relLinkPose);
    }

    public override string ToString()
    {
        return base.ToString() + ": " + this.name + "(" + this.numInputs.ToString() + ")";
    }
}

