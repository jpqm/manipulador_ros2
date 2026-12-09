using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.UrdfImporter;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

/// <summary>
/// Recebe /joint_states do ROS 2 e aplica os angulos nas juntas (ArticulationBody) do robo importado.
/// Anexe este script na raiz do robo (arctos_urdf) ou aponte o campo 'Robo' no Inspector.
/// </summary>
public class TesteConexaoROS2 : MonoBehaviour
{
    [Header("Configuracao ROS 2")]
    [SerializeField] private GameObject robo;
    [SerializeField] private string topicoJuntas = "/joint_states";

    [Header("Estabilidade Visual (evita o robo desabar no Play)")]
    [SerializeField] private bool configurarFisicaVisual = true;
    [SerializeField] private float stiffness = 10000f;
    [SerializeField] private float damping = 1000f;
    [SerializeField] private float forceLimit = 10000f;

    private readonly Dictionary<string, ArticulationBody> _juntas = new Dictionary<string, ArticulationBody>();
    private ROSConnection _ros;
    private bool _conectado;
    private bool _erroReportado;

    void Start()
    {
        GameObject alvo = robo != null ? robo : gameObject;

        if (configurarFisicaVisual)
        {
            foreach (var ab in alvo.GetComponentsInChildren<ArticulationBody>())
            {
                if (ab.isRoot) ab.immovable = true;
                ab.useGravity = false;
                if (ab.jointType != ArticulationJointType.FixedJoint)
                {
                    var drive = ab.xDrive;
                    drive.stiffness = stiffness;
                    drive.damping = damping;
                    drive.forceLimit = forceLimit;
                    ab.xDrive = drive;
                }
            }
            foreach (var col in alvo.GetComponentsInChildren<Collider>())
                col.enabled = false;
        }

        foreach (var uj in alvo.GetComponentsInChildren<UrdfJoint>())
        {
            if (!string.IsNullOrEmpty(uj.jointName)
                && uj.TryGetComponent<ArticulationBody>(out var ab)
                && ab.jointType != ArticulationJointType.FixedJoint)
            {
                _juntas[uj.jointName] = ab;
            }
        }

        Debug.Log($"[ROS2] {_juntas.Count} juntas mapeadas em '{alvo.name}'.");
        if (_juntas.Count == 0)
            Debug.LogWarning("[ROS2] Nenhuma junta URDF encontrada. Anexe o script no objeto raiz do robo ou preencha o campo 'Robo'.");

        _ros = ROSConnection.GetOrCreateInstance();
        Debug.Log($"[ROS2] Conectando em {_ros.RosIPAddress}:{_ros.RosPort}...");
        _ros.Subscribe<JointStateMsg>(topicoJuntas, OnJointState);
        _ros.Subscribe<StringMsg>("/manipulador_status", OnStatus);
    }

    void Update()
    {
        if (!_conectado && !_erroReportado && _ros.HasConnectionError)
        {
            _erroReportado = true;
            Debug.LogWarning($"[ROS2] Sem resposta de {_ros.RosIPAddress}:{_ros.RosPort}. Verifique se o iniciar.sh esta rodando e o IP/porta no ROS Settings.");
        }
    }

    void OnJointState(JointStateMsg msg)
    {
        if (!_conectado)
        {
            _conectado = true;
            Debug.Log($"[ROS2] Conectado! Recebendo {topicoJuntas} ({msg.name.Length} juntas).");
        }

        int n = Mathf.Min(msg.name.Length, msg.position.Length);
        for (int i = 0; i < n; i++)
        {
            if (!_juntas.TryGetValue(msg.name[i], out var ab)) continue;

            var drive = ab.xDrive;
            // joint1..joint6 chegam em radianos (graus no xDrive); jaw1/jaw2 ja chegam em metros
            drive.target = ab.jointType == ArticulationJointType.PrismaticJoint
                ? (float)msg.position[i]
                : (float)msg.position[i] * Mathf.Rad2Deg;
            ab.xDrive = drive;
        }
    }

    void OnStatus(StringMsg msg)
    {
        Debug.Log($"[ROS2] /manipulador_status: {msg.data}");
    }
}
