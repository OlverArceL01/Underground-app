
using UnityEngine;
using Unity.MLAgents.Sensors;

public class GrayscaleCameraSensorComponent : SensorComponent
{
    [Header("Camera")]
    public Camera targetCamera;

    [Header("Sensor Settings")]
    public string sensorName = "GrayscaleCamera";

    [Range(16, 128)]
    public int width = 32;

    [Range(16, 128)]
    public int height = 32;

    public override ISensor[] CreateSensors()
    {
        if (targetCamera == null)
        {
            Debug.LogError(
                "GrayscaleCameraSensor: Missing Camera reference.",
                this
            );

            return new ISensor[0];
        }

        var sensor = new CameraSensor(
            targetCamera,
            width,
            height,
            true,
            sensorName,
            SensorCompressionType.PNG,
            ObservationType.Default
        );

        return new ISensor[] { sensor };
    }
}
