using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

[System.Serializable]
public class RouteData
{
    public Vector3 origin;
    public Vector3 target;
    public string name;

    public int totalEpisodes;
    public int successes;

    public float successRate = 0.5f;

    private const float EmaAlpha = 0.1f;

    public RouteData(Vector3 origin, Vector3 target, string name)
    {
        this.origin = origin;
        this.target = target;
        this.name = name;
    }

    public void RegisterSuccess(StatsRecorder stats)
    {
        RegisterStats(stats, "success");
        successes++;
        UpdateStatistics(stats, 1f);
    }

    public void RegisterTimeout(StatsRecorder stats)
    {
        RegisterStats(stats, "timeout");
        UpdateStatistics(stats, 0f);
    }

    public void RegisterFall(StatsRecorder stats)
    {
        RegisterStats(stats, "fall");
        UpdateStatistics(stats, 0f);
    }

    public void RegisterHighCollision(StatsRecorder stats, string tag)
    {
        RegisterStats(stats, "high collision", tag);
        UpdateStatistics(stats, 0f);
    }

    public void RegisterLowCollision(StatsRecorder stats, string tag)
    {
        RegisterStats(stats, "low collision", tag);
    }


    private void RegisterStats(StatsRecorder stats, string state, string tag = "")
    {
        stats.Add("Robot/Timeout",
            state == "timeout" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/Fall",
            state == "fall" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/High Collision",
            state == "high collision" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/High Collision Machinery",
            state == "high collision" && tag == "Machinery" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/High Collision Workers",
            state == "high collision" && tag == "Workers" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/High Collision Rocks",
            state == "high collision" && tag == "Rocks" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/High Collision Mine",
            state == "high collision" && tag == "Mine" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/Low Collision",
            state == "low collision" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/Low Collision Machinery",
            state == "low collision" && tag == "Machinery" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/Low Collision Workers",
            state == "low collision" && tag == "Workers" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/Low Collision Rocks",
            state == "low collision" && tag == "Rocks" ? 1f : 0f,
            StatAggregationMethod.Average);

        stats.Add("Robot/Low Collision Mine",
            state == "low collision" && tag == "Mine" ? 1f : 0f,
            StatAggregationMethod.Average);
    }


    private void UpdateStatistics(StatsRecorder stats, float result)
    {
        totalEpisodes++;

        if (totalEpisodes == 1)
            successRate = result;
        else
            successRate = EmaAlpha * result
                        + (1f - EmaAlpha) * successRate;

        stats.Add(
            $"Robot/SuccessRate/route/{name}",
            successRate,
            StatAggregationMethod.Average
        );
    }
}