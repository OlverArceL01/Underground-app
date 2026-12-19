
using UnityEngine;
using Unity.MLAgents.Sensors;

public class Lidar3DSensorComponent : SensorComponent
{
    [Header("LiDAR")]
    public Lidar3D lidar;

    [Header("Sensor Settings")]
    public string sensorName = "Lidar3D";

    public override ISensor[] CreateSensors()
    {
        if (lidar == null)
        {
            Debug.LogError(
                "Lidar3DSensor: Missing Lidar3D reference.",
                this
            );

            return new ISensor[0];
        }

        return new ISensor[]
        {
            new Lidar3DSensor(lidar, sensorName)
        };
    }
}
