using UnityEngine;

public class StateController : MonoBehaviour
{
    public float dt = 0.02f;

    [HideInInspector]
    public bool simPaused;

    DiceRigidbody WhiteDie;
    CylinderRigidBody WhiteCylinder;
    Rigidbody YellowDie;
    Rigidbody YellowCylinder;

    bool _advanceFrame;
    bool _advanceFrameDone;

    SimState _YellowDieSavedState;
    SimState _YellowCylinderSavedState;

    struct SimState
    {
        public Vector3 position;
        public Quaternion rotation;
        public Vector3 linear_velocity;
        public Vector3 angular_velocity;
    }

    void Start()
    {
        WhiteDie = GameObject.Find("WhiteDice").GetComponent<DiceRigidbody>();
        WhiteCylinder = GameObject.Find("WhiteCylinder").GetComponent<CylinderRigidBody>();
        YellowDie = GameObject.Find("YellowDice").GetComponent<Rigidbody>();
        YellowCylinder = GameObject.Find("YellowCylinder").GetComponent<Rigidbody>();
        simPaused = false;
        ResetSimulation();
    }

    void Update()
    {
        if (Input.GetKeyDown(KeyCode.R))
        {
            ResetSimulation();
        }
        else if (Input.GetKeyDown(KeyCode.Space))
        {
            simPaused = !simPaused;
            if (simPaused)
            {
                PauseSimulation();
            }
            else
            {
                ResumeSimulation();
            }
        }
        else if (Input.GetKeyDown(KeyCode.RightArrow) && simPaused)
        {
            _advanceFrame = true;
            _advanceFrameDone = false;
            WhiteDie.AdvanceTimeStep();
            WhiteCylinder.AdvanceTimeStep();
        }
    }

    void ResetSimulation()
    {
        WhiteDie.ResetState();
        WhiteCylinder.ResetState();
        YellowDie.position = WhiteDie.initialPosition + 2 * Vector3.right;
        YellowDie.rotation = Quaternion.Euler(WhiteDie.initialRotation);
        YellowDie.velocity = WhiteDie.initialVelocity;
        YellowDie.angularVelocity = Vector3.zero;
        YellowCylinder.position = WhiteCylinder.initialPosition + 2 * Vector3.right;
        YellowCylinder.rotation = Quaternion.Euler(WhiteCylinder.initialRotation);
        YellowCylinder.velocity = WhiteCylinder.initialVelocity;
        YellowCylinder.angularVelocity = Vector3.zero;
        SaveState();
    }

    void PauseSimulation()
    {
        simPaused = true;
        SaveState();
        YellowDie.isKinematic = true;
        YellowCylinder.isKinematic = true;
    }

    void ResumeSimulation()
    {
        simPaused = false;
        YellowDie.isKinematic = false;
        YellowCylinder.isKinematic = false;
        LoadState();
    }

    void SaveState()
    {
        _YellowDieSavedState.position = YellowDie.position;
        _YellowDieSavedState.rotation = YellowDie.rotation;
        _YellowDieSavedState.linear_velocity = YellowDie.velocity;
        _YellowDieSavedState.angular_velocity = YellowDie.angularVelocity;
        _YellowCylinderSavedState.position = YellowCylinder.position;
        _YellowCylinderSavedState.rotation = YellowCylinder.rotation;
        _YellowCylinderSavedState.linear_velocity = YellowCylinder.velocity;
        _YellowCylinderSavedState.angular_velocity = YellowCylinder.angularVelocity;
    }

    void LoadState()
    {
        YellowDie.position = _YellowDieSavedState.position;
        YellowDie.rotation = _YellowDieSavedState.rotation;
        YellowDie.velocity = _YellowDieSavedState.linear_velocity;
        YellowDie.angularVelocity = _YellowDieSavedState.angular_velocity;

        YellowCylinder.position = _YellowCylinderSavedState.position;
        YellowCylinder.rotation = _YellowCylinderSavedState.rotation;
        YellowCylinder.velocity = _YellowCylinderSavedState.linear_velocity;
        YellowCylinder.angularVelocity = _YellowCylinderSavedState.angular_velocity;
    }

    void OnDrawGizmos()
    {
#if UNITY_EDITOR
        if (!Application.isPlaying)
        {
            WhiteDie = GameObject.Find("WhiteDice").GetComponent<DiceRigidbody>();
            WhiteCylinder = GameObject.Find("WhiteCylinder").GetComponent<CylinderRigidBody>();
            YellowDie = GameObject.Find("YellowDice").GetComponent<Rigidbody>();
            YellowCylinder = GameObject.Find("YellowCylinder").GetComponent<Rigidbody>();
            WhiteDie.transform.position = WhiteDie.initialPosition;
            WhiteDie.transform.rotation = Quaternion.Euler(WhiteDie.initialRotation);
            WhiteCylinder.transform.position = WhiteCylinder.initialPosition;
            WhiteCylinder.transform.rotation = Quaternion.Euler(WhiteCylinder.initialRotation);
            YellowDie.transform.position = WhiteDie.initialPosition + 2 * Vector3.right;
            YellowDie.transform.rotation = Quaternion.Euler(WhiteDie.initialRotation);
            YellowCylinder.transform.position = WhiteCylinder.initialPosition + 3 * Vector3.right;
            YellowCylinder.transform.rotation = Quaternion.Euler(WhiteCylinder.initialRotation);
        }
#endif
    }

    void FixedUpdate()
    {
        if (simPaused && _advanceFrame)
        {
            if (!_advanceFrameDone)
            {
                YellowDie.isKinematic = false;
                YellowCylinder.isKinematic = false;
                LoadState();
                _advanceFrameDone = true;
            }
            else
            {
                SaveState();
                YellowDie.isKinematic = true;
                YellowCylinder.isKinematic = true;
                _advanceFrame = false;
                _advanceFrameDone = false;
            }
        }
    }
}
