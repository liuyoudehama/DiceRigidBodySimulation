using System.Collections.Generic;
using UnityEngine;

public abstract class BaseRigidbody : MonoBehaviour
{
    /*
    --------------------------------------------------------------------------------------------------------------------
    */

    // Part 1: Rigid body initial simulation states
    public Vector3 m_init_position;
    public Vector3 m_init_rotation;
    public Vector3 m_init_velocity;

    // Part 2: Rigid body core simulation state
    protected Vector3 m_core_sim_state_position;
    protected Quaternion m_core_sim_state_rotation;
    protected Vector3 m_core_sim_state_linear_velocity;
    protected Vector3 m_core_sim_state_angular_velocity;

    // Part 3: Physical properties and parameters
    // Part 3.1: Geometries
    protected abstract float ComputeSDF(Vector3 worldPoint);
    protected abstract Vector3 ComputeSDFGradient(Vector3 worldPoint);
    protected abstract Vector3[] LocalVertices { get; }
    // Part 3.2: Physical properties
    protected abstract Matrix3x3 InertiaRefMatrix { get; }

    public float mass;
    public float ks;  // Not used in impulse method
    public float kd;  // Not used in impulse method
    public float mu;  // Coefficient of friction
    public float restitution = 0.5f;  // Coefficient of restitution (e), 0 = inelastic, 1 = elastic
    public float collisionThreshold = 0.02f;  // Distance threshold for collision detection
    public float minVelocityThreshold = 0.01f;  // Below this, treat as resting contact
    public float g = 9.81f;

    // Part 4: Physical simulation toggles
    public bool usePositionCorrection = false;  // Toggle for Baumgarte stabilization
    public bool useGyroscopicEffects = false;  // Toggle for gyroscopic effects (can be unstable)
    
    // Part 5: Rigid body interaction controllers
    public StateController controller;
    public GameObject slopedPlane;
    

    /*
    ------------------------------------------------------------------------------------------------------------------
    */


    // Collision Contact point structure
    private struct CollisionContactPoint
    {
        public Vector3 CCP_position;
        public Vector3 CCP_normal;
        public float CCP_penetrationDepth;
        public BaseRigidbody CCP_otherBody;
        
        public CollisionContactPoint(Vector3 pos, Vector3 norm, float depth, BaseRigidbody other = null)
        {
            CCP_position = pos;
            CCP_normal = norm;
            CCP_penetrationDepth = depth;
            CCP_otherBody = other;
        }
    }


    /*
    ------------------------------------------------------------------------------------------------------------------
    */

    // Unity Callbacks and Simulation Routines
    
    void Start()
    {
        ResetState();
    }

    public void ResetState()
    {
        m_core_sim_state_position = m_init_position;
        m_core_sim_state_rotation = Quaternion.Euler(m_init_rotation);
        Debug.Log($"Reset BodyName:{gameObject.name} Position to {m_core_sim_state_position} and Rotation to {m_core_sim_state_rotation.eulerAngles}");
        
        m_core_sim_state_linear_velocity = m_init_velocity;
        m_core_sim_state_angular_velocity = Vector3.zero;
    }

    void FixedUpdate()
    {
        if (!controller.simPaused)
        {
            AdvanceTimeStep();
        }
        transform.position = m_core_sim_state_position;
        transform.rotation = m_core_sim_state_rotation;
        Time.fixedDeltaTime = controller.dt;
    }

    public void AdvanceTimeStep()
    {
        Integrate(controller.dt);
    }
    
    /*
    ------------------------------------------------------------------------------------------------------------------
    */

    // Key Simulation Methods
    private void Integrate(float deltaTime)
    {
        
        // Step 2: Resolve collisions using impulses
        ResolveCollisions();
        
        // Step 3: Update angular velocity considering gyroscopic effects
        if (useGyroscopicEffects && m_core_sim_state_angular_velocity.magnitude > 1e-6f)
        {
            Matrix3x3 I_world_inv = GetWorldInertiaInverse();
            Matrix3x3 R = new Matrix3x3(m_core_sim_state_rotation);
            Matrix3x3 RT = R.transpose;
            Matrix3x3 I_local = InertiaRefMatrix;
            Matrix3x3 I_world = R * I_local * RT;
            
            Vector3 L = I_world * m_core_sim_state_angular_velocity;
            Vector3 gyroscopicTorque = Vector3.Cross(m_core_sim_state_angular_velocity, L);
            Vector3 angularAccel = I_world_inv * gyroscopicTorque;
            
            m_core_sim_state_angular_velocity += angularAccel * deltaTime;
        }
        
        // Step 4: Update rotation based on updated angular velocity
        if (m_core_sim_state_angular_velocity.magnitude > 1e-6f)
        {
            float angle = m_core_sim_state_angular_velocity.magnitude * deltaTime;
            Vector3 axis = m_core_sim_state_angular_velocity.normalized;
            Quaternion deltaRotation = Quaternion.AngleAxis(angle * Mathf.Rad2Deg, axis);
            m_core_sim_state_rotation = deltaRotation * m_core_sim_state_rotation;
            m_core_sim_state_rotation.Normalize();
        }
        
        // Step 5: Apply gravity AFTER collision resolution
        Vector3 gravityAcceleration = new Vector3(0, -g, 0);
        m_core_sim_state_linear_velocity += gravityAcceleration * deltaTime;

        Debug.Log($"Applied gravity to BodyName:{gameObject.name}, New Velocity: {m_core_sim_state_linear_velocity}");
        Debug.Log($"BodyName:{gameObject.name} Position: {m_core_sim_state_position}, Velocity: {m_core_sim_state_linear_velocity}");


        /*
            m_core_sim_state_linear_velocity updated, now update position
        */
        m_core_sim_state_position += m_core_sim_state_linear_velocity * deltaTime;
    }
    
    private void ResolveCollisions()
    {
        List<CollisionContactPoint> contacts = GetAllContacts();
        
        // Group contacts by similar positions to avoid double-counting
        // If multiple contacts are very close, they might be from the same collision
        List<CollisionContactPoint> uniqueContacts = new List<CollisionContactPoint>();

        Vector3 linear_velocity_last_frame = m_core_sim_state_linear_velocity;

        foreach (var contact in contacts)
        {
            bool isDuplicate = false;
            foreach (var existing in uniqueContacts)
            {
                if ((contact.CCP_position - existing.CCP_position).magnitude < 0.05f &&
                    contact.CCP_otherBody == existing.CCP_otherBody)
                {
                    isDuplicate = true;
                    break;
                }
            }
            if (!isDuplicate)
            {
                uniqueContacts.Add(contact);
            }
        }
        
        foreach (var contact in uniqueContacts)
        {
            // Optional: Position correction (Baumgarte stabilization)
            // This is a numerical fix, not physics
            if (usePositionCorrection && contact.CCP_penetrationDepth > 0.001f)
            {
                float correctionPercent = 0.2f;
                float slop = 0.01f;
                float correctionMagnitude = Mathf.Max(contact.CCP_penetrationDepth - slop, 0f) * correctionPercent;
                
                if (contact.CCP_otherBody == null)
                {
                    // Static collision
                    m_core_sim_state_position += contact.CCP_normal * correctionMagnitude;
                }
                else
                {
                    // Dynamic collision
                    float totalMass = mass + contact.CCP_otherBody.mass;
                    float thisRatio = contact.CCP_otherBody.mass / totalMass;
                    float otherRatio = mass / totalMass;
                    
                    m_core_sim_state_position += contact.CCP_normal * correctionMagnitude * thisRatio;
                    contact.CCP_otherBody.m_core_sim_state_position -= contact.CCP_normal * correctionMagnitude * otherRatio;
                }
            }
            
            // Calculate relative velocity at contact point
            Vector3 r = contact.CCP_position - m_core_sim_state_position;
            Vector3 pointVel = linear_velocity_last_frame + Vector3.Cross(m_core_sim_state_angular_velocity, r);
            Vector3 relativeVel = pointVel;
            
            if (contact.CCP_otherBody != null)
            {
                Vector3 r_other = contact.CCP_position - contact.CCP_otherBody.m_core_sim_state_position;
                Vector3 otherPointVel = contact.CCP_otherBody.m_core_sim_state_linear_velocity + 
                                       Vector3.Cross(contact.CCP_otherBody.m_core_sim_state_angular_velocity, r_other);
                relativeVel = pointVel - otherPointVel;
            }
            
            // Check if objects are separating
            float normalVel = Vector3.Dot(relativeVel, contact.CCP_normal);
            if (normalVel > 0) continue;
            
            // Calculate impulse denominator
            Vector3 rCrossN = Vector3.Cross(r, contact.CCP_normal);
            Matrix3x3 I_inv = GetWorldInertiaInverse();
            Vector3 angularFactor = I_inv * rCrossN;
            float denominator = 1f / mass + Vector3.Dot(Vector3.Cross(angularFactor, r), contact.CCP_normal);
            
            if (contact.CCP_otherBody != null)
            {
                Vector3 r_other = contact.CCP_position - contact.CCP_otherBody.m_core_sim_state_position;
                Vector3 rCrossN_other = Vector3.Cross(r_other, contact.CCP_normal);
                Matrix3x3 I_inv_other = contact.CCP_otherBody.GetWorldInertiaInverse();
                Vector3 angularFactor_other = I_inv_other * rCrossN_other;
                denominator += 1f / contact.CCP_otherBody.mass + 
                              Vector3.Dot(Vector3.Cross(angularFactor_other, r_other), contact.CCP_normal);
            }
            
            // Normal impulse magnitude
            float j = -(1f + restitution) * normalVel / denominator;
            
            // Clamp impulse to prevent absurd values
            j = Mathf.Max(j, 0f); // Only apply separating impulse
            
            Vector3 impulse = j * contact.CCP_normal;
            
            // Apply normal impulse
            m_core_sim_state_linear_velocity += impulse / mass;
            
            Debug.Log($"Applied normal impulse to BodyName:{gameObject.name}, Impulse: {impulse}, New Velocity: {m_core_sim_state_linear_velocity}");
            
            m_core_sim_state_angular_velocity += I_inv * Vector3.Cross(r, impulse);
            
            if (contact.CCP_otherBody != null)
            {
                Vector3 r_other = contact.CCP_position - contact.CCP_otherBody.m_core_sim_state_position;
                contact.CCP_otherBody.m_core_sim_state_linear_velocity -= impulse / contact.CCP_otherBody.mass;
                contact.CCP_otherBody.m_core_sim_state_angular_velocity -= contact.CCP_otherBody.GetWorldInertiaInverse() * 
                                                      Vector3.Cross(r_other, impulse);
            }
            
            // Friction impulse
            // Recalculate relative velocity after normal impulse
            pointVel = m_core_sim_state_linear_velocity + Vector3.Cross(m_core_sim_state_angular_velocity, r);
            relativeVel = pointVel;
            
            if (contact.CCP_otherBody != null)
            {
                Vector3 r_other = contact.CCP_position - contact.CCP_otherBody.m_core_sim_state_position;
                Vector3 otherPointVel = contact.CCP_otherBody.m_core_sim_state_linear_velocity + 
                                       Vector3.Cross(contact.CCP_otherBody.m_core_sim_state_angular_velocity, r_other);
                relativeVel = pointVel - otherPointVel;
            }
            
            normalVel = Vector3.Dot(relativeVel, contact.CCP_normal);
            Vector3 tangent = relativeVel - contact.CCP_normal * normalVel;
            
            if (tangent.magnitude > 1e-6f)
            {
                tangent.Normalize();
                
                float tangentVel = Vector3.Dot(relativeVel, tangent);
                Vector3 rCrossT = Vector3.Cross(r, tangent);
                Vector3 angularFactorT = I_inv * rCrossT;
                float denominatorT = 1f / mass + Vector3.Dot(Vector3.Cross(angularFactorT, r), tangent);
                
                if (contact.CCP_otherBody != null)
                {
                    Vector3 r_other = contact.CCP_position - contact.CCP_otherBody.m_core_sim_state_position;
                    Vector3 rCrossT_other = Vector3.Cross(r_other, tangent);
                    Matrix3x3 I_inv_other = contact.CCP_otherBody.GetWorldInertiaInverse();
                    Vector3 angularFactorT_other = I_inv_other * rCrossT_other;
                    denominatorT += 1f / contact.CCP_otherBody.mass + 
                                   Vector3.Dot(Vector3.Cross(angularFactorT_other, r_other), tangent);
                }
                
                float jt = -tangentVel / denominatorT;
                float effectiveMu = contact.CCP_otherBody != null ? 
                    (mu + contact.CCP_otherBody.mu) * 0.5f : mu;
                
                // Coulomb friction cone
                jt = Mathf.Clamp(jt, -effectiveMu * j, effectiveMu * j);
                Vector3 frictionImpulse = jt * tangent;
                
                m_core_sim_state_linear_velocity += frictionImpulse / mass;
                
                Debug.Log($"Applied friction impulse to BodyName:{gameObject.name}, Impulse: {frictionImpulse}, New Velocity: {m_core_sim_state_linear_velocity}");
                
                m_core_sim_state_angular_velocity += I_inv * Vector3.Cross(r, frictionImpulse);
                
                if (contact.CCP_otherBody != null)
                {
                    Vector3 r_other = contact.CCP_position - contact.CCP_otherBody.m_core_sim_state_position;
                    contact.CCP_otherBody.m_core_sim_state_linear_velocity -= frictionImpulse / contact.CCP_otherBody.mass;
                    contact.CCP_otherBody.m_core_sim_state_angular_velocity -= contact.CCP_otherBody.GetWorldInertiaInverse() * 
                                                          Vector3.Cross(r_other, frictionImpulse);
                }
            }
        }
    }

    private List<BaseRigidbody> GetOtherRigidbodies()
    {
        List<BaseRigidbody> others = new List<BaseRigidbody>();
        BaseRigidbody[] allBodies = FindObjectsOfType<BaseRigidbody>();
        
        foreach (var body in allBodies)
        {
            if (body != this && body.gameObject.name.StartsWith("White"))
            {
                others.Add(body);
            }
        }
        
        return others;
    }

    // Check collision between this body's vertex and another body using SDF
    private bool CheckVertexBodyCollision(Vector3 vertex, BaseRigidbody otherBody, 
                                         out Vector3 contactPoint, out Vector3 normal, out float depth)
    {
        contactPoint = vertex;
        
        // CRITICAL: Only check collision if this object's instance ID is less than the other's
        // This prevents double-counting collisions (A->B and B->A)
        // Exception: We still detect the collision but only the lower ID object will resolve it
        
        // Use the other body's SDF to check if this vertex is inside
        float sdf = otherBody.ComputeSDF(vertex);
        
        if (sdf < collisionThreshold)
        {
            // Only process if we are the "owner" of this collision pair
            if (GetInstanceID() >= otherBody.GetInstanceID())
            {
                depth = 0f;
                normal = Vector3.zero;
                return false; // Detected but don't process
            }
            
            depth = collisionThreshold - sdf;
            // Normal points from other body's surface toward the vertex (outward from other body)
            normal = otherBody.ComputeSDFGradient(vertex).normalized;
            if (normal.magnitude < 0.1f)
            {
                // Gradient is zero, use direction from other body's center
                normal = (vertex - otherBody.m_core_sim_state_position).normalized;
            }
            return true;
        }
        
        depth = 0f;
        normal = Vector3.zero;
        return false;
    }

    private List<CollisionContactPoint> GetAllContacts()
    {
        List<CollisionContactPoint> contacts = new List<CollisionContactPoint>();
        
        // Get slope and ground information
        Vector3 slopeNormal = slopedPlane.transform.up;
        Vector3 slopePoint = slopedPlane.transform.position;
        Vector3 groundNormal = Vector3.up;
        float groundHeight = 0f;
        
        // Check each vertex
        foreach (Vector3 localVertex in LocalVertices)
        {
            Vector3 worldVertex = m_core_sim_state_rotation * localVertex + m_core_sim_state_position;
            
            // Check ground collision
            float distToGround = worldVertex.y - groundHeight;
            if (distToGround < collisionThreshold)
            {
                contacts.Add(new CollisionContactPoint(
                    worldVertex,
                    groundNormal,
                    collisionThreshold - distToGround
                ));
            }
            
            // Check slope collision
            Vector3 vertexToPlane = worldVertex - slopePoint;
            float distToSlope = Vector3.Dot(vertexToPlane, slopeNormal);
            
            if (distToSlope < collisionThreshold)
            {
                contacts.Add(new CollisionContactPoint(
                    worldVertex,
                    slopeNormal,
                    collisionThreshold - distToSlope
                ));
            }
            
            // Check collision with other rigid bodies (always check, don't skip)
            List<BaseRigidbody> others = GetOtherRigidbodies();
            foreach (var otherBody in others)
            {
                if (CheckVertexBodyCollision(worldVertex, otherBody, 
                    out Vector3 contactPos, out Vector3 contactNormal, out float contactDepth))
                {
                    contacts.Add(new CollisionContactPoint(
                        contactPos,
                        contactNormal,
                        contactDepth,
                        otherBody
                    ));
                }
            }
        }
        
        return contacts;
    }

    private Vector3 GetPointVelocity(Vector3 worldPoint)
    {
        Vector3 r = worldPoint - m_core_sim_state_position;
        return m_core_sim_state_linear_velocity + Vector3.Cross(m_core_sim_state_angular_velocity, r);
    }
    private Matrix3x3 GetWorldInertiaInverse()
    {
        Matrix3x3 R = new Matrix3x3(m_core_sim_state_rotation);
        Matrix3x3 RT = R.transpose;
        Matrix3x3 I_local = InertiaRefMatrix;
        Matrix3x3 I_world = R * I_local * RT;
        return I_world.inverse;
    }

}