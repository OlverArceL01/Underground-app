
using UnityEngine;
using Unity.MLAgents.Sensors;

public class Lidar3DSensor : ISensor
{
    private readonly Lidar3D lidar;
    private readonly string sensorName;

    private const int Channels = 1;

    public Lidar3DSensor(
        Lidar3D lidar,
        string sensorName = "Lidar3D"
    )
    {
        this.lidar = lidar;
        this.sensorName = sensorName;
    }

    public ObservationSpec GetObservationSpec()
    {
        return ObservationSpec.Visual(
            Channels,
            lidar.verticalResolution,
            lidar.horizontalResolution
        );
    }

    public int Write(ObservationWriter writer)
    {
        lidar.Scan();

        int width = lidar.horizontalResolution;
        int height = lidar.verticalResolution;

        float[] distances = lidar.GetObservations();

        for (int v = 0; v < height; v++)
        {
            for (int h = 0; h < width; h++)
            {
                writer[0, v, h] = distances[v * width + h];
            }
        }

        return height * width;
    }

    public byte[] GetCompressedObservation()
    {
        return null;
    }

    public CompressionSpec GetCompressionSpec()
    {
        return CompressionSpec.Default();
    }

    public string GetName()
    {
        return sensorName;
    }

    public ObservationType GetObservationType()
    {
        return ObservationType.Default;
    }

    public void Update() { }

    public void Reset() { }
}
