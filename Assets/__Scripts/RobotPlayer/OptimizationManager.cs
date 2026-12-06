using UnityEngine;
using Unity.Mathematics;
using NUnit.Framework;
using System;
using System.Runtime.CompilerServices;
using CsvHelper;
using System.Linq;


public class OptimizationManager
{
    public static FieldDebugView fieldDebugView;
    private static double simDT = 2e-2;
    static int numNoteConstraints = 1;
    static int numWallConstraints = 0;
    static int numBombConstraints = 0;


    private static double[] theta0;
    public static ConnectedLimbSystem robotSys;
    public static bool optRunning = false;


    private static (double[], double[]) StateDerivatives(double[] states, OptiInfoContainer optiInfo)
    {
        //Debug.Log("State Derivative Calculation");
        Debug.Log(optiInfo.times[0]);
        Debug.Log(optiInfo.times[^1]);
        // determines the velocities and accelerations required to get the states vector
        double[] velocities = new double[optiInfo.totalNumStates];
        double[] acceleraitons = new double[optiInfo.totalNumStates];

        int lastStatesStart = optiInfo.totalNumStates - robotSys.numInputs - 1;


        // first and last entry depend on the start and end indeces not the optimization list
        for(int j = 0; j < robotSys.numInputs; j++)
        {
            //Debug.Log($"t=0 derivative calculation {j}");
            velocities[j] = (states[j + 1] - optiInfo.startState[j]) * 0.5 / simDT;
            //Debug.Log($"t=end derivative calculation {j}");
            velocities[lastStatesStart + j] = (optiInfo.endState[j] - states[lastStatesStart + j]) * 0.5 / simDT;
        }

        for(int i = 1; i < optiInfo.numTimeSteps - 1; i++)
        {
            //Debug.Log($"t={i} state calculation");

            //outer loop to get time index, inner loop to step through joint index
            for(int j = 1; j < robotSys.numInputs; j++)
            {
                //Debug.Log($"index {j}");
                velocities[j + i * robotSys.numInputs] = (states[j + (i + 1) * robotSys.numInputs] - states[j + (i - 1) * robotSys.numInputs]) / simDT;
            }
        }
        //Debug.Log("Accelerations start");

        // first and last entry depend on the start and end indeces not the optimization list
        for(int j = 0; j < robotSys.numInputs; j++)
        {
            acceleraitons[j] = (velocities[j + 1] - optiInfo.startVel[j]) * 0.5 / simDT;
            acceleraitons[lastStatesStart + j] = (optiInfo.endVel[j] - velocities[lastStatesStart + j]) * 0.5 / simDT;
        }

        for(int i = 1; i < optiInfo.numTimeSteps - 1; i++)
        {
            //outer loop to get time index, inner loop to step through joint index
            for(int j = 1; j < robotSys.numInputs; j++)
            {
                acceleraitons[j + i * robotSys.numInputs] = (velocities[j + (i + 1) * robotSys.numInputs] - velocities[j + (i - 1) * robotSys.numInputs]) / simDT;
            }
        }
        //Debug.Log("State derivatives finished");
        return (velocities, acceleraitons);
    }


    public static void FindOptimalTrajectory(double startTime, double endTime, double[] startState, double[] startVel, double[] startAccel, double[] endState, double[] endVel, double[] endAccel)
    {
        optRunning = true;

        //robot setup
        robotSys = RobotManager.robotSystem;


        float songDuration = SongManager.GetSongLength();


        theta0 = new double[robotSys.numInputs]; // nominal start positions
        for(int i = 2; i < theta0.Length; i++)
        {
            theta0[i] = 0; // (robotSys.jointUpperLimits[i] + robotSys.jointLowerLimits[i]) / 2;
        }
        OptiInfoContainer optiInfo = new OptiInfoContainer(ObjectManager.Instance, startTime, endTime, startState, startVel, startAccel, endState, endVel, endAccel);
        theta0[1] = robotSys.limbs[optiInfo.pelvisIndex].homePose[1, 3];


        //initialize optimization guess and long bounds vectors
        double[] optiInitialStates = new double[optiInfo.totalNumStates];
        double[] optiLowerBounds = new double[optiInfo.totalNumStates];
        double[] optiUpperBounds = new double[optiInfo.totalNumStates];
        for(int i = 0; i < optiInfo.totalNumStates; i++)
        {
            optiInitialStates[i] = theta0[i % robotSys.numInputs];
            optiLowerBounds[i] = robotSys.jointLowerLimits[i % robotSys.numInputs];
            optiUpperBounds[i] = robotSys.jointUpperLimits[i % robotSys.numInputs];
        }
        double[] s = new double[optiInfo.totalNumStates];
        Array.Fill(s, 1);


        // ObjectManager.Instance.noteManager.Objects contains the notes when a map is loaded

        double[] constraintLowerBounds;
        double[] constraintUpperBounds;
        (constraintLowerBounds, constraintUpperBounds) = SetupConstraints(optiInfo);


        double epsx = 0.000001;
        int maxits = 0;
        alglib.minnlcstate state;
        alglib.minnlcreport rep;
        double[] optimalTraj = new double[optiInfo.totalNumStates];

        //
        // Create optimizer object and tune its settings:
        // * epsx=0.000001  stopping condition for inner iterations
        // * s=[1,1]        all variables have unit scale
        // * set ORBIT solver
        //
        alglib.minnlccreate(optiInfo.totalNumStates, optiInitialStates, out state);
        alglib.minnlcsetcond(state, epsx, maxits);
        alglib.minnlcsetscale(state, s);
        alglib.minnlcsetalgosqp(state);
        alglib.minnlcsetbc(state, optiLowerBounds, optiUpperBounds);
        alglib.trace_file("SQP", "C:\\Program Files (x86)\\Steam\\steamapps\\common\\Beat Saber\\Beat Saber_Data\\CustomWIPLevels\\Mr. Capgras short\\trace.log");

        alglib.minnlcsetnlc2(state, constraintLowerBounds, constraintUpperBounds);

        Debug.Log("Starting Optimization");
        try
        {
            alglib.minnlcoptimize(state, OptimizerFunction, null, (object)optiInfo);
        }
        catch(alglib.alglibexception e)
        {
            Debug.LogError($"ALGLIB: {e.msg}");
            throw;
        }
        alglib.minnlcresults(state, out optimalTraj, out rep);
        Debug.Log("Finished Optimization");

        using var writer = CsvWriter.ToFile("F:\\OneDrive - purdue.edu\\Documents\\Beat Saber\\CustomWIPLevels\\Mr. Capgras short\\EasyOpt.csv");
        writer.WriteHeader("time", "State");
        for(int i = 0; i < optiInfo.numTimeSteps; i++)
        {
            writer.WriteRecord(optiInfo.times[i].ToString(), string.Join(", ", optimalTraj[(i * robotSys.numInputs)..((i + 1) * robotSys.numInputs)]));
        }

    }
    private static (double[], double[]) SetupConstraints(OptiInfoContainer optiInfo)
    {
        //[note constraints, wall constraints, bomb constraints]
        optiInfo.totalConstraints = numNoteConstraints * optiInfo.noteObjects.Length + numWallConstraints * optiInfo.wallObjects.Length + numBombConstraints * optiInfo.bombObjects.Length;

        double[] constraintLowerBounds = new double[optiInfo.totalConstraints];
        double[] constraintUpperBounds = new double[optiInfo.totalConstraints];


        for(int i = 0; i < optiInfo.noteObjects.Length; i++)
        {
            constraintUpperBounds[numNoteConstraints * i] = 1; // 0.01 * 0.01; //115 scoring radius squared 
            constraintLowerBounds[numNoteConstraints * i] = -1; // 0.01 * 0.01; //115 scoring radius squared 
        }

        return (constraintLowerBounds, constraintUpperBounds);
    }


    private static int NearestTimeIndex(float objectTime, double[] times)
    {
        int index = -1;
        for(int i = 0; i < times.Length; i++)
        {
            if(objectTime < times[i])
            {
                index = i;
                break;
            }
        }
        if(index == -1)
        {
            Debug.Log(new ArgumentOutOfRangeException($"{objectTime} not in time list"));
        }
        if(math.abs(objectTime - times[index]) > objectTime - times[index - 1])
        {
            index -= 1;
        }
        return index;
    }

    private static void EvaluateCost(ref double cost, ref double[,] jac, double[] torques, double[,] wideTorqueJac, double[][,] pelvisPoses, double[,][,] pelvisPosesJac, OptiInfoContainer optiInfo)
    {
        const double stiffness = 1;
        double[] pelvisPositions = new double[3 * optiInfo.numTimeSteps]; //[x1 y1 z1 x2 y2 z2...]^T
        double[,] pelvisPositionsJac = new double[3 * optiInfo.numTimeSteps, optiInfo.totalNumStates];
        for(int i = 0; i < optiInfo.numTimeSteps; i++)
        {
            // change in pelvis position from starting position to keep pelvis near zero position
            pelvisPositions[i] = pelvisPoses[i][0, 3] - robotSys.limbs[optiInfo.pelvisIndex].homePose[0, 3];
            pelvisPositions[i + 1] = pelvisPoses[i][1, 3] - robotSys.limbs[optiInfo.pelvisIndex].homePose[1, 3];
            pelvisPositions[i + 2] = pelvisPoses[i][2, 3] - robotSys.limbs[optiInfo.pelvisIndex].homePose[2, 3];

            for(int j = 0; j < robotSys.numInputs; j++)
            {
                int timeIndex = 3 * i;
                pelvisPositionsJac[timeIndex, i * robotSys.numInputs + j] = pelvisPosesJac[i, j][0, 3];
                pelvisPositionsJac[timeIndex + 1, i * robotSys.numInputs + j] = pelvisPosesJac[i, j][1, 3];
                pelvisPositionsJac[timeIndex + 2, i * robotSys.numInputs + j] = pelvisPosesJac[i, j][2, 3];
            }
        }
        cost = SE3.Dot(torques, torques) + stiffness * SE3.Dot(pelvisPositions, pelvisPositions);


        double[,] torqueJac = SE3.MatMul(wideTorqueJac, optiInfo.fullStateToFiniteMap);
        alglib.rmatrixgemm(1, optiInfo.totalNumStates, optiInfo.totalNumStates, 2, SE3.RowFromVect(torques), 0, 0, 0, torqueJac, 0, 0, 0, 0, jac, 0, 0);

        alglib.rmatrixgemm(1, optiInfo.totalNumStates, pelvisPositions.Length, 2, SE3.RowFromVect(pelvisPositions), 0, 0, 0, pelvisPositionsJac, 0, 0, 0, 1, jac, 0, 0);
    }
    private static void EvaluateConstraints(ref double[] foutput, ref double[,] jac,
                                                OptiInfoContainer optiInfo, double[] states,
                                                double[][,] lHandPoses, double[,][,] lHandPosesJac,
                                                double[][,] rhandPoses, double[,][,] rhandPosesJac,
                                                double[][,] headPoses, double[,][,] headPosesJac)
    {
        double[] constraints = new double[optiInfo.totalConstraints];
        double njs = BeatmapManager.CurrentDifficulty.noteJumpSpeed;
        for(int noteIndex = 0; noteIndex < optiInfo.noteObjects.Length; noteIndex++)
        {
            Note curNote = optiInfo.noteObjects[noteIndex];
            int timeIndex = NearestTimeIndex(curNote.Time, optiInfo.times);
            int lookAwayDelta = (int)(0.05 / simDT); // means the hand hits within +- 0.05 seconds

            //Debug.Log(timeIndex);
            //Debug.Log(optiInfo.times[timeIndex]);

            double[][,] handPoses = rhandPoses;
            double[,][,] handPosesJac = rhandPosesJac;
            if(curNote.Color == 0)
            {
                handPoses = lHandPoses;
                handPosesJac = lHandPosesJac;
            }
            int timeStart = math.max(0, timeIndex - lookAwayDelta);
            int timeEnd = math.min(timeIndex + lookAwayDelta, optiInfo.times.Length);
            int timeDelta = timeEnd - timeStart;
            double[] positionErrorMagnitudes = new double[timeDelta];
            double[] positionError = new double[3 * timeDelta];
            double[,] positionErrorMagJac = new double[timeDelta, 3 * timeDelta];
            double[,] handPositionsJac = new double[3 * timeDelta, robotSys.numInputs];
            for(int j = 0; j < timeDelta; j++)
            {
                double[] handPos = SE3.ExtractPosePos(handPoses[j]);
                int timeIndexAdj = 3 * j;
                positionError[timeIndexAdj] = handPos[0] - curNote.Position[0];
                positionError[timeIndexAdj + 1] = handPos[1] - curNote.Position[1];
                positionError[timeIndexAdj + 2] = handPos[2] - (curNote.Time - optiInfo.times[j + timeStart]) * njs * 0.5;

                // scalar rescales max allowed error to 1 
                positionErrorMagnitudes[j] = (positionError[timeIndexAdj] * positionError[timeIndexAdj] + positionError[timeIndexAdj + 1] * positionError[timeIndexAdj + 1] + positionError[timeIndexAdj + 2] * positionError[timeIndexAdj + 2]) / (0.01 * 0.01); 
                positionErrorMagJac[j, 3 * j] = 2 * positionError[3 * j] / (0.01 * 0.01);
                positionErrorMagJac[j, 3 * j + 1] = 2 * positionError[3 * j + 1] / (0.01 * 0.01);
                positionErrorMagJac[j, 3 * j + 2] = 2 * positionError[3 * j + 2] / (0.01 * 0.01);
                for(int i = 0; i < robotSys.numInputs; i++)
                {
                    handPositionsJac[timeIndexAdj, i] = handPosesJac[timeIndex, i][0, 3];
                    handPositionsJac[timeIndexAdj + 1, i] = handPosesJac[timeIndex, i][1, 3];
                    handPositionsJac[timeIndexAdj + 2, i] = handPosesJac[timeIndex, i][2, 3];
                }
            }


            (double[] softMax, double[,] softMaxJac) = SoftMax(positionErrorMagnitudes, -1.5);
            foutput[1 + noteIndex * numNoteConstraints] = SE3.Dot(softMax, positionErrorMagnitudes);
            fieldDebugView.Capture(new double[][] { softMax });
            //Debug.Log("Matrix Sizes");

            //Debug.Log($"softMaxJac: [{softMaxJac.GetLength(0)}, {softMaxJac.GetLength(1)}]");
            //Debug.Log($"positionErrorMagnitudes: [{positionErrorMagnitudes.Length}]");
            //Debug.Log($"softMax: [{softMax.Length}]");
            
            double[] smoothedMaxJac = SE3.MatAdd(SE3.MatMul(softMaxJac, positionErrorMagnitudes), softMax);
            //Debug.Log($"smoothedMaxJac: [{smoothedMaxJac.Length}]");
            //Debug.Log($"positionErrorMagJac: [{positionErrorMagJac.GetLength(0)}, {positionErrorMagJac.GetLength(1)}]");

            double[] costPositionJac = SE3.MatMul(smoothedMaxJac, positionErrorMagJac);
            //Debug.Log($"costPositionJac: [{costPositionJac.Length}]")
            //Debug.Log($"handPositionsJac: [{handPositionsJac.GetLength(0)}, {handPositionsJac.GetLength(1)}]");

            alglib.rmatrixgemm(1, robotSys.numInputs, costPositionJac.Length, 1, SE3.RowFromVect(costPositionJac), 0, 0, 0, handPositionsJac, 0, 0, 0, 0, jac, 1 + noteIndex * numNoteConstraints, timeStart * robotSys.numInputs);
        }
    }

    private static (double[], double[,]) SoftMax(double[] inputs, double temperature = 1)
    {
        int numEntries = inputs.Length;
        double maxInput;
        if(temperature > 0) maxInput = inputs.Max();
        else maxInput = inputs.Min();

        double[] softMax = new double[numEntries];
        double[,] softMaxJac = new double[numEntries, numEntries];

        double[] exponentials = new double[numEntries];
        double denominator = 0;
        for(int i = 0; i < numEntries; i++)
        {
            exponentials[i] = math.exp(temperature * (inputs[i] - maxInput));
            denominator += exponentials[i];
        }
        for(int i = 0; i < numEntries; i++)
        {
            softMax[i] = exponentials[i] / denominator;
        }
        for(int i = 0; i < numEntries; i++)
        {
            for(int j = 0; j < numEntries; j++)
            {
                softMaxJac[i, j] = -temperature * softMax[i] * softMax[j];
                if(i == j)
                {
                    softMaxJac[i, j] += temperature*softMax[i];
                }
            }
        }
        Debug.Log(SE3.ArrayToString(softMax));


        return (softMax, softMaxJac);
    }

    public static void OptimizerFunction(double[] states, double[] foutput, double[,] jac, object obj)
    {
        Debug.Log("Calling optimizer function");
        OptiInfoContainer optiInfo = (OptiInfoContainer)obj;
        double[] velocities;
        double[] accelerations;
        (velocities, accelerations) = StateDerivatives(states, optiInfo);

        double[] allTorques = new double[optiInfo.totalNumStates];
        double[,] wideTorqueJac = new double[optiInfo.totalNumStates, optiInfo.totalNumStates * 3]; // wide because it's j(theta, dtheta, ddtheta) not j(theta)

        double[][,] lHandPoses = new double[optiInfo.numTimeSteps][,];
        double[,][,] lHandPosesJac = new double[optiInfo.numTimeSteps, robotSys.numInputs][,];

        double[][,] rhandPoses = new double[optiInfo.numTimeSteps][,];
        double[,][,] rHandPosesJac = new double[optiInfo.numTimeSteps, robotSys.numInputs][,];

        double[][,] headPoses = new double[optiInfo.numTimeSteps][,];
        double[,][,] headPosesJac = new double[optiInfo.numTimeSteps, robotSys.numInputs][,];

        double[][,] pelvisPoses = new double[optiInfo.numTimeSteps][,];
        double[,][,] pelvisPosesJac = new double[optiInfo.numTimeSteps, robotSys.numInputs][,];

        double[] torqueHolder;
        double[][,] poseHolder;
        double[,] tauJacobianHolder;
        double[,][,] worldPoseJacobianHolder;

        //Debug.Log("Point 1");
        for(int i = 0; i < optiInfo.numTimeSteps; i++)
        {
            int startIndex = i * robotSys.numInputs;
            int stopIndex = startIndex + robotSys.numInputs;
            (torqueHolder, poseHolder, tauJacobianHolder, worldPoseJacobianHolder) = robotSys.InverseDynamicsInputs(states[startIndex..stopIndex],
                                                                                                                    velocities[startIndex..stopIndex],
                                                                                                                    accelerations[startIndex..stopIndex]);
            //Debug.Log("Point 2");
            lHandPoses[i] = poseHolder[optiInfo.lHandIndex];
            rhandPoses[i] = poseHolder[optiInfo.rHandIndex];
            headPoses[i] = poseHolder[optiInfo.headIndex];
            pelvisPoses[i] = poseHolder[optiInfo.pelvisIndex];
            //Debug.Log("Point 3");
            alglib.rmatrixcopy(robotSys.numInputs, 3 * robotSys.numInputs, tauJacobianHolder, 0, 0, wideTorqueJac, startIndex, startIndex * 3);

            for(int j = 0; j < robotSys.numInputs; j++)
            {
                allTorques[i * robotSys.numInputs + j] = torqueHolder[j];
                lHandPosesJac[i, j] = worldPoseJacobianHolder[optiInfo.lHandIndex, j];
                rHandPosesJac[i, j] = worldPoseJacobianHolder[optiInfo.rHandIndex, j];
                headPosesJac[i, j] = worldPoseJacobianHolder[optiInfo.headIndex, j];
                pelvisPosesJac[i, j] = worldPoseJacobianHolder[optiInfo.pelvisIndex, j];
            }
        }

        //Debug.Log("Point 4");
        EvaluateCost(ref foutput[0], ref jac, allTorques, wideTorqueJac, pelvisPoses, pelvisPosesJac, optiInfo);
        //Debug.Log("Point 5");
        EvaluateConstraints(ref foutput, ref jac, optiInfo, states, lHandPoses, lHandPosesJac, rhandPoses, rHandPosesJac, headPoses, headPosesJac);

        optiInfo.iterationCounter++;
        //Debug.Log($"Function call: {optiInfo.iterationCounter}");
    }


    public class OptiInfoContainer
    {
        public Note[] noteObjects;
        public Wall[] wallObjects;
        public Bomb[] bombObjects;
        public double[] times;
        public int totalConstraints;
        public int numTimeSteps;
        public int totalNumStates;
        public int headIndex;
        public int lHandIndex;
        public int rHandIndex;
        public int pelvisIndex;
        public double[] startState;
        public double[] startVel;
        public double[] startAccel;
        public double[] endState;
        public double[] endVel;
        public double[] endAccel;
        public double[,] fullStateToFiniteMap; //a big matrix that maps a diagonal matrix of the jacobians(theta, dtheta, ddtheta) to jacobian(theta)

        public int iterationCounter = 0;

        public OptiInfoContainer(ObjectManager manager, double startTime, double endTime, double[] startState, double[] startVel, double[] startAccel, double[] endState, double[] endVel, double[] endAccel)
        {
            this.times = new double[(int)((endTime - startTime) / simDT) - 1];
            this.times[0] = startTime + simDT; // should keep time steps in the range between the actual start time and end time 
            // [start t1 ... tn end] includes the start end times, but the optimization goes over [t1...tn]
            for(int i = 1; i < times.Length; i++)
            {
                times[i] = times[i - 1] + simDT;
            }

            this.headIndex = robotSys.FindLimbByName("neck").inputOffset;
            this.lHandIndex = robotSys.FindLimbByName("leftHand").inputOffset;
            this.rHandIndex = robotSys.FindLimbByName("rightHand").inputOffset;
            this.pelvisIndex = robotSys.FindLimbByName("pelvis").inputOffset;
            this.numTimeSteps = times.Length;
            this.totalNumStates = numTimeSteps * robotSys.numInputs;

            this.startState = startState;
            this.startVel = startVel;
            this.startAccel = startAccel;
            this.endState = endState;
            this.endVel = endVel;
            this.endAccel = endAccel;


            double[][][,] mapBlocks = new double[3 * numTimeSteps][][,];
            double[,] eyeStates = SE3.Identity(robotSys.numInputs);
            double[,] velScaling = SE3.MatMulScalar(eyeStates, .5 / simDT); // I/2/dt
            double[,] negVelScaling = SE3.MatMulScalar(eyeStates, -0.5 / simDT); // -I/2/dt
            double[,] accelScaling = SE3.MatMulScalar(velScaling, 0.5 / simDT); // I/4/dt**2
            double[,] negAccelScaling = SE3.MatMulScalar(velScaling, -1.0 / simDT); // -I/2/dt**2

            // creates a block matrix that represents that transform done in StateDerivatives basically
            for(int i = 0; i < numTimeSteps; i++)
            {
                {
                    int blockRowIndex = 3 * i;
                    mapBlocks[blockRowIndex] = new double[numTimeSteps][,];
                    mapBlocks[blockRowIndex + 1] = new double[numTimeSteps][,];
                    mapBlocks[blockRowIndex + 2] = new double[numTimeSteps][,];
                    mapBlocks[blockRowIndex][i] = eyeStates;
                    mapBlocks[blockRowIndex + 2][i] = negAccelScaling;

                    if(i > 0)
                    {
                        mapBlocks[blockRowIndex + 1][i - 1] = negVelScaling;
                    }
                    if(i < numTimeSteps - 1)
                    {
                        mapBlocks[blockRowIndex + 1][i + 1] = velScaling;
                    }
                    if(i > 1)
                    {
                        mapBlocks[blockRowIndex + 2][i - 2] = accelScaling;
                    }
                    if(i < numTimeSteps - 2)
                    {
                        mapBlocks[blockRowIndex + 2][i + 2] = accelScaling;
                    }
                }
            }

            this.fullStateToFiniteMap = SE3.BlockMatrix(mapBlocks);

            MapElementList<Note> noteObjects = manager.noteManager.Objects;
            MapElementList<Wall> wallObjects = manager.wallManager.Objects;
            MapElementList<Bomb> bombObjects = manager.bombManager.Objects;

            int noteStart = noteObjects.GetFirstIndex((float)startTime, x => x.Time > (float)startTime);
            int noteEnd = noteObjects.GetLastIndex((float)startTime, x => x.Time < (float)endTime);
            this.noteObjects = new Note[noteEnd - noteStart];
            for(int i = 0; i < this.noteObjects.Length; i++)
            {
                this.noteObjects[i] = noteObjects[noteStart + i];
            }

            int wallStart = wallObjects.GetFirstIndex((float)startTime, x => x.Time > (float)startTime);
            int wallEnd = wallObjects.GetLastIndex((float)startTime, x => x.Time < (float)endTime);
            this.wallObjects = new Wall[wallEnd - wallStart];
            for(int i = 0; i < this.wallObjects.Length; i++)
            {
                this.wallObjects[i] = wallObjects[wallStart + i];
            }

            int bombStart = bombObjects.GetFirstIndex((float)startTime, x => x.Time > (float)startTime);
            int bombEnd = bombObjects.GetLastIndex((float)startTime, x => x.Time < (float)endTime);
            this.bombObjects = new Bomb[bombEnd - bombStart];
            for(int i = 0; i < this.bombObjects.Length; i++)
            {
                this.bombObjects[i] = bombObjects[bombStart + i];
            }
        }

    }
}

