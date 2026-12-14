using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using System.Linq;

public class RobotAgent : Agent
{
    public int robotID = 0;

    [Header("References")]
    public Robot robotController;

    [Header("LiDAR Sensors")]
    public Lidar3D[] lidars;

    public float maxDistance = 450f;
    public float maxSpeed = 20f;
    public float maxAngularSpeed = 5f;
    
    private GameObject targetMarker;

    [SerializeField] private int requiredTargetSteps = 150;
    [SerializeField] private float targetRadius = 5f;

    private int targetSteps = 0;

    private Vector3 currentPositionXZ;
    private Vector3 previousPositionXZ;

    private BoxCollider bodyCollider;

    public float maxSuspensionLength = 2f;

    private StatsRecorder stats;

    private float previousDistance;

    private int maxSteps = 0;

    private bool episodeEnded;

    private Transform target;

    private RouteManager routeManager;
    private RouteData routeData;

    [SerializeField] private float irreversibleFallAngle = 80f;

    public override void Initialize()
    {
        stats = Academy.Instance.StatsRecorder;
        routeManager = FindAnyObjectByType<RouteManager>();

        if (routeManager == null)
                Debug.LogError("RouteManager no encontrado.");
        if (robotController == null)
            robotController = GetComponent<Robot>();

        if (robotController == null)
        {
            enabled = false;
            return;
        }

        GameObject targetObject = new GameObject("RobotTarget");
        target = targetObject.transform;

        CreateTargetMarker();
        bodyCollider = GetComponent<BoxCollider>();
    }

    public override void OnEpisodeBegin()
    {
        routeData = routeManager.GetRoute(stats);

        if(routeData == null)
        {
            enabled = false;
            Debug.LogError("No se pudo obtener una ruta.");
            return;
        }

        episodeEnded = false;
        target.position = routeData.target;

        robotController.SetAgentInput(0f, 0f);

        float[] initialAngles =
        {
            -20f, -15f, -10f, -5f,
            0f,
            5f,  10f,  15f, 20f
        };

        float randomAngle = initialAngles[Random.Range(0, initialAngles.Length)];

        transform.SetPositionAndRotation(
            routeData.origin,
            Quaternion.Euler(0f, randomAngle, 0f)
        );

        robotController.Reset();

        targetSteps = 0;
        currentPositionXZ = new Vector3(
            transform.position.x, 0f, transform.position.z
        );
        previousPositionXZ = currentPositionXZ;


        previousDistance = GetDistanceXZ(
            transform.position,
            target.position
        );
        maxSteps = 0;
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        // Target Direction
        Vector3 direction = target.position - transform.position;
        direction.y = 0f;
        Vector3 localDirection = transform.InverseTransformDirection(direction.normalized);
        sensor.AddObservation(localDirection);

        // Target Distance
        float distance = GetDistanceXZ(transform.position, target.position);
        sensor.AddObservation(Mathf.Clamp01(distance / maxDistance));
        // Debug.Log($"distance: {distance}");

        // Local Orientation
        sensor.AddObservation(transform.InverseTransformDirection(Vector3.up));

        // Local Velocity
        Vector3 velocity = transform.InverseTransformDirection(robotController.Velocity);
        sensor.AddObservation(velocity / maxSpeed);
        // Debug.Log($"velocity: {velocity}");

        // Angular Velocity
        Vector3 angularVelocity = transform.InverseTransformDirection(robotController.AngularVelocity);
        sensor.AddObservation(angularVelocity / maxAngularSpeed);
        // Debug.Log($"angular: {angularVelocity}");

        foreach (Lidar3D lidar in lidars)
        {
            lidar.Scan();

            float[] distances = lidar.GetObservations();

            sensor.AddObservation(distances);
        }
    }


    public override void OnActionReceived(ActionBuffers actions)
    {
        float steering = actions.ContinuousActions[0];
        float throttle = actions.ContinuousActions[1];
        robotController.SetAgentInput(steering, throttle);

        previousPositionXZ = currentPositionXZ;
        Vector3 pos = transform.position;
        currentPositionXZ = new Vector3(pos.x, 0f, pos.z);

        if (CheckFall()) return;
        CalculateProgressReward();
        if (CheckTarget()) return;
        if(CheckMaxStep()) return;
    }

    private void CalculateProgressReward()
    {
        float currentDistance = GetDistanceXZ(
            transform.position,
            target.position
        );

        float forwardVelocity = Vector3.Dot(
            robotController.Velocity,
            transform.forward
        );

        // 1. Immediate discrete progress
        float progress = previousDistance - currentDistance;

        float denseReward = 0f;

        if (progress > 0.01f && forwardVelocity > 0f)
            denseReward = progress * 10f;
        else if (progress < -0.01f)
            denseReward = progress * 10f;

        AddReward(denseReward);
        // if(denseReward != 0f)
        //     Debug.Log($"[Dense Reward]: {denseReward}");
        previousDistance = currentDistance;

        stats.Add(
            "Robot/Forward Velocity",
            forwardVelocity,
            StatAggregationMethod.Average
        );
    }

    private bool CheckTarget()
    {
        float distance = GetDistanceXZ(
            transform.position,
            target.position
        );

        stats.Add(
            "Robot/Arrival",
            distance > targetRadius ? 0f: 1f,
            StatAggregationMethod.Average
        );

        if (distance > targetRadius)
        {
            targetSteps = 0;
            return false;
        }

        float positionVariation = Vector3.Distance(
            currentPositionXZ,
            previousPositionXZ
        );

        if (positionVariation < 0.1f)
        {
            targetSteps++;
            AddReward(0.1f);
            // Debug.Log($"[Target Step Reward]: {0.1f}");
        }
        else
        {
            targetSteps = 0;
        }

        stats.Add(
            "Robot/StabilityProgress",
            (float)targetSteps / requiredTargetSteps,
            StatAggregationMethod.Average
        );

        if (targetSteps >= requiredTargetSteps)
        {
            if(episodeEnded) return true;

            episodeEnded = true;
            routeData.RegisterSuccess(stats);
            stats.Add(
                $"FinalDistances/route/{routeData.name}",
                previousDistance,
                StatAggregationMethod.Average
            );
            AddReward(1f);
            // Debug.Log($"[Required Steps Reward]: {1f}");
            EndEpisode();
            return true;
        }

        return false;
    }

    private bool CheckFall()
    {
        float upAngle = Vector3.Angle(transform.up, Vector3.up);

        float forwardVertical = Mathf.Abs(
            Vector3.Dot(transform.forward, Vector3.up)
        );

        float rightVertical = Mathf.Abs(
            Vector3.Dot(transform.right, Vector3.up)
        );

        bool irreversible =
            upAngle >= irreversibleFallAngle ||
            forwardVertical > 0.7f ||
            rightVertical > 0.7f;

        if (irreversible)
        {
            if (episodeEnded) return true;

            episodeEnded = true;
            routeData.RegisterFall(stats);

            stats.Add(
                $"FinalDistances/route/{routeData.name}",
                previousDistance,
                StatAggregationMethod.Average
            );

            AddReward(-1f);
            // Debug.Log(
            //     $"[Irreversible Fall] Up: {upAngle:F1} | " +
            //     $"Forward Y: {forwardVertical:F2} | " +
            //     $"Right Y: {rightVertical:F2}"
            // );

            EndEpisode();
            return true;
        }
        return false;
    }


    private bool CheckMaxStep()
    {
        maxSteps++;
        if (maxSteps >= 5000)
        {
            if(episodeEnded) return true;
            episodeEnded = true;
            routeData.RegisterTimeout(stats);
            stats.Add(
                $"FinalDistances/route/{routeData.name}",
                previousDistance,
                StatAggregationMethod.Average
            );
            EndEpisode();
            return true;
        }
        return false;
    }

    private void OnCollisionEnter(Collision collision)
    {
        foreach (ContactPoint contact in collision.contacts)
        {
            if (contact.thisCollider != bodyCollider)
                continue;
            float impactSpeed = Mathf.Abs(
                Vector3.Dot(collision.relativeVelocity, contact.normal)
            );
            string collisionTag = collision.gameObject.tag;
            if (impactSpeed > 5f)
            {
                if(episodeEnded) return;
                episodeEnded = true;
                routeData.RegisterHighCollision(stats, collisionTag);
                stats.Add(
                    $"FinalDistances/route/{routeData.name}",
                    previousDistance,
                    StatAggregationMethod.Average
                );
                AddReward(-1f);
                // Debug.Log($"[High Collision]: {-1f}");
                EndEpisode();
                return;
            }
            else if (impactSpeed > 1)
            {
                routeData.RegisterLowCollision(stats, collisionTag);
                AddReward(-0.001f);
                // Debug.Log($"[Low Collision]: {-0.001f}");
                return;
            }
        }
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var actions = actionsOut.ContinuousActions;
        Vector2 movement = UnityEngine.InputSystem.InputSystem
                .actions["Move"].ReadValue<Vector2>();
        actions[0] = movement.x;
        actions[1] = movement.y;
    }

    private float GetDistanceXZ(Vector3 a, Vector3 b)
    {
        a.y = 0f;
        b.y = 0f;

        return Vector3.Distance(a, b);
    }

    private void Update()
    {
        if (target == null || targetMarker == null)
            return;

        targetMarker.transform.position = target.position;
    }

    private void CreateTargetMarker()
    {
        targetMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        targetMarker.name = "TargetMarker";

        targetMarker.transform.localScale = Vector3.one * 2f;

        Destroy(targetMarker.GetComponent<Collider>());

        Renderer renderer = targetMarker.GetComponent<Renderer>();
        renderer.material.color = Color.yellow;
    }

}