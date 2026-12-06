using System;
using System.IO;
using Newtonsoft.Json.Linq;
using Unity.Mathematics;
using Unity.VisualScripting;
using UnityEngine;
using CsvHelper;


public class HumanRenderer : MonoBehaviour
{
    public ConnectedLimbSystem robotSys;
    public GameObject saberPrefab;
    public double[] theta;

    private float prevTime = 0;
    public bool fileReady = false;
    private string trajectoryPath = "F:\\OneDrive - purdue.edu\\Documents\\Beat Saber\\CustomWIPLevels\\Mr. Capgras short\\EasyOpt.csv";
    private float[] csvTimes = null;
    private double[][] csvThetas = null;

    void Start()
    {
        robotSys = HumanLimbSystem.generate();

        Limb leftHand = robotSys.FindLimbByName("leftHand");
        GameObject leftSaber = GameObject.Instantiate(saberPrefab);
        leftSaber.transform.rotation = Quaternion.Euler(0, -90, 0);
        leftSaber.transform.parent = leftHand.visObject.transform;

        Limb rightHand = robotSys.FindLimbByName("rightHand");
        GameObject rightSaber = GameObject.Instantiate(saberPrefab);
        rightSaber.transform.rotation = Quaternion.Euler(0, 90, 0);
        rightSaber.transform.parent = rightHand.visObject.transform;

        theta = new double[robotSys.numInputs];
        fileReady = File.Exists(trajectoryPath);
    }

    // Update is called once per frame
    void Update()
    {
        float time = Time.fixedTime;
        const float dt = 0.05f;
        bool readFile = SettingsManager.GetBool("robotFile");

        if(fileReady && readFile)
        {
            if(null == csvTimes)
            {
                var fileReader = CsvReader.FromFile(trajectoryPath);
                float previewTime = SongManager.GetSongTime();
                while(fileReader.Read()) //annoying thing to get the number of rows

                csvTimes = new float[fileReader.RowNumber];
                csvThetas = new double[fileReader.RowNumber][];
                fileReader.Dispose();
                fileReader = CsvReader.FromFile(trajectoryPath);
                while(fileReader.Read())
                {
                    //Debug.Log(fileReader.RowNumber);
                    csvTimes[fileReader.RowNumber - 1] = fileReader.Parse<float>(fileReader.GetFieldIndex("time"));
                    string thetaString = fileReader.GetString(fileReader.GetFieldIndex("State"));
                    string[] thetaSplit = thetaString.Split(",");

                    csvThetas[fileReader.RowNumber - 1] = new double[robotSys.numInputs];
                    //Debug.Log(thetaString);
                    for(int j = 0; j < robotSys.numInputs; j++)
                    {
                        //Debug.Log(j);
                        //Debug.Log(csvThetas[fileReader.RowNumber - 1]);
                        //Debug.Log(csvThetas[fileReader.RowNumber - 1][j]);
                        //Debug.Log(thetaSplit[j]);
                        csvThetas[fileReader.RowNumber - 1][j] = Convert.ToDouble(thetaSplit[j]);
                    }
                }
                fileReader.Dispose();

                //Debug.Log(SE3.ArrayToString(csvTimes));
                //Debug.Log(csvTimes.Length);
                //Debug.Log(SE3.ArrayToString(csvThetas));
            }

            int timeIndex = 0;
            float songTime = SongManager.GetSongLength() * TimeManager.Progress;
            for(int i = 0; i < csvTimes.Length; i++)
            {
                if(csvTimes[i] > songTime)
                {
                    timeIndex = i;
                    break;
                }
            }
            theta = csvThetas[timeIndex];
        }
        else
        {
            csvTimes = null;
            csvThetas = null;
            float theta1 = SettingsManager.GetFloat("usertheta1") * Mathf.PI;
            float theta2 = SettingsManager.GetFloat("usertheta2") * Mathf.PI;
            float theta3 = SettingsManager.GetFloat("usertheta3") * Mathf.PI;
            float[] userTheta = { theta1, theta2, theta3 };
            double[] userHolder = new double[theta.Length];
            for(int i = 3; i < theta.Length; i++)
            {
                userHolder[i] = userTheta[3 * (i - 3) / theta.Length];
            }

            theta = userHolder;
        }


        if(time - prevTime > dt)
        {
            robotSys.OrientGameObjects(theta);
            prevTime = time;
            //Debug.Log($"[{string.Join(",", theta)}]");
        }
    }
}
