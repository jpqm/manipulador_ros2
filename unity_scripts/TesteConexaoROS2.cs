using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

/// <summary>
/// Script minimo para validar a comunicacao entre Unity e ROS 2 (iniciar.sh).
/// Anexe a qualquer GameObject vazio na cena e entre em Play Mode.
/// </summary>
public class TesteConexaoROS2 : MonoBehaviour
{
    private ROSConnection _ros;
    private bool _conectado;
    private bool _erroReportado;

    void Start()
    {
        _ros = ROSConnection.GetOrCreateInstance();
        Debug.Log($"[ROS2] Conectando em {_ros.RosIPAddress}:{_ros.RosPort}...");

        _ros.Subscribe<JointStateMsg>("/joint_states", OnJointState);
        _ros.Subscribe<StringMsg>("/manipulador_status", OnStatus);
    }

    void Update()
    {
        if (!_conectado && !_erroReportado && _ros.HasConnectionError)
        {
            _erroReportado = true;
            Debug.LogWarning($"[ROS2] Sem resposta de {_ros.RosIPAddress}:{_ros.RosPort}. Verifique se o iniciar.sh está rodando e o IP/porta no ROS Settings.");
        }
    }

    void OnJointState(JointStateMsg msg)
    {
        if (_conectado) return;
        _conectado = true;
        Debug.Log($"[ROS2] Conectado! Recebendo /joint_states ({msg.name.Length} juntas).");
    }

    void OnStatus(StringMsg msg)
    {
        Debug.Log($"[ROS2] /manipulador_status: {msg.data}");
    }
}
