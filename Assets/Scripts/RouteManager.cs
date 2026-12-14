using UnityEngine;
using System.Collections.Generic;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

public class RouteManager : MonoBehaviour
{
    public static RouteManager Instance;

    public List<RouteData> routes = new();

    [Header("Curriculum")]
    [Range(0f, 1f)]
    private int unlockedRouteCount = 1;
    [SerializeField] private float unlockSuccessThreshold = 0.95f;
    [SerializeField] private int minimumEpisodesToUnlock = 100;

    private Transform routesRoot;

    private void Awake()
    {
        if (Instance != null && Instance != this)
        {
            Destroy(gameObject);
            return;
        }

        Instance = this;
        LoadRoutes();
    }

    private void LoadRoutes()
    {
        routesRoot = GameObject.Find("Routes")?.transform;

        if (routesRoot == null)
        {
            Debug.LogError("No se encontró el objeto Routes.");
            return;
        }

        routes.Clear();

        string[] levels = { "Easy", "Medium", "Hard" };

        foreach (string levelName in levels)
        {
            Transform level = routesRoot.Find(levelName);

            if (level == null)
            {
                Debug.LogWarning($"No se encontró el nivel {levelName}.");
                continue;
            }

            foreach (Transform route in level)
            {
                Transform origin = route.Find("origin");
                Transform target = route.Find("target");

                if (origin == null || target == null)
                {
                    Debug.LogWarning($"Ruta {route.name} incompleta.");
                    continue;
                }

                routes.Add(new RouteData(
                    origin.position,
                    target.position,
                    route.name
                ));
            }
        }

        routes.Sort((a, b) =>
        {
            int.TryParse(a.name, out int numA);
            int.TryParse(b.name, out int numB);

            return numA.CompareTo(numB);
        });

        unlockedRouteCount = routes.Count > 0 ? 1 : 0;

        Debug.Log(
            $"Total: {routes.Count} | " +
            $"Rutas disponibles: {unlockedRouteCount}"
        );
    }

    private void UpdateCurriculum(StatsRecorder stats)
    {
        if (unlockedRouteCount >= routes.Count)
            return;

        int currentIndex = unlockedRouteCount - 1;
        RouteData route = routes[currentIndex];

        if (route.totalEpisodes < minimumEpisodesToUnlock)
            return;

        float successRate = route.successRate;

        stats.Add(
            "Robot/SuccessRate/UnlockRoute",
            successRate,
            StatAggregationMethod.Average
        );

        if (successRate >= unlockSuccessThreshold)
        {
            unlockedRouteCount++;

            Debug.Log(
                $"Curriculum: {unlockedRouteCount}/{routes.Count} rutas desbloqueadas. " +
                $"Ruta dominada: {route.name} | " +
                $"SuccessRate: {successRate:F3} | " +
                $"Episodes: {route.totalEpisodes}"
            );
        }
    }

    public RouteData GetRoute(StatsRecorder stats)
    {
        UpdateCurriculum(stats);

        if (unlockedRouteCount == 0)
            return null;

        float totalWeight = 0f;

        for (int i = 0; i < unlockedRouteCount; i++)
        {
            totalWeight += Mathf.Max(
                0.05f,
                1f - routes[i].successRate
            );
        }

        float random = Random.Range(0f, totalWeight);

        for (int i = 0; i < unlockedRouteCount; i++)
        {
            RouteData route = routes[i];

            float weight = Mathf.Max(
                0.05f,
                1f - route.successRate
            );

            random -= weight;

            if (random <= 0f)
                return route;
        }

        return routes[unlockedRouteCount - 1];
    }
}
