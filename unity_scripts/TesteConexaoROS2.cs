using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.UrdfImporter;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

/// <summary>
/// Recebe /joint_states do ROS 2 e reproduz a trajetoria suavemente nas juntas (ArticulationBody).
/// Anexe este script na raiz do robo (arctos_urdf) ou aponte o campo 'Robo' no Inspector.
/// </summary>
public class TesteConexaoROS2 : MonoBehaviour
{
    private struct JuntaMapeada
    {
        public string nome;
        public ArticulationBody ab;
    }

    [Header("Configuracao ROS 2")]
    [SerializeField] private GameObject robo;
    [SerializeField] private string topicoJuntas = "/joint_states";

    [Header("Reproducao da Trajetoria")]
    [SerializeField] private float fpsRecebido = 30f;
    [SerializeField, Range(0.1f, 3f)] private float escalaVelocidade = 1f;
    [SerializeField] private bool modoCinematico = true;

    [Header("Estabilidade Visual (evita o robo desabar no Play)")]
    [SerializeField] private bool configurarFisicaVisual = true;
    [SerializeField] private float stiffness = 10000f;
    [SerializeField] private float damping = 1000f;
    [SerializeField] private float forceLimit = 10000f;

    private readonly List<JuntaMapeada> _juntas = new List<JuntaMapeada>();
    private readonly Dictionary<string, int> _indicePorNome = new Dictionary<string, int>();
    private readonly Queue<float[]> _filaPoses = new Queue<float[]>();

    private float[] _poseAtual;
    private float[] _poseDestino;
    private float[] _ultimaPoseEnfileirada;
    private float[] _poseInterpolada;
    private float _progresso;
    private bool _temEstadoInicial;
    private bool _emTransicao;

    private ROSConnection _ros;
    private bool _conectado;
    private bool _erroReportado;

    void Start()
    {
        // Mantem o Unity rodando sem foco para nao acumular mensagens enquanto opera o RViz2
        Application.runInBackground = true;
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
                _indicePorNome[uj.jointName] = _juntas.Count;
                _juntas.Add(new JuntaMapeada { nome = uj.jointName, ab = ab });
            }
        }

        int total = _juntas.Count;
        _poseAtual = new float[total];
        _poseDestino = new float[total];
        _ultimaPoseEnfileirada = new float[total];
        _poseInterpolada = new float[total];

        Debug.Log($"[ROS2] {total} juntas mapeadas em '{alvo.name}'.");
        if (total == 0)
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

        if (!_temEstadoInicial) return;

        if (!_emTransicao && _filaPoses.Count > 0)
        {
            _poseDestino = _filaPoses.Dequeue();
            _progresso = 0f;
            _emTransicao = true;
        }

        if (!_emTransicao) return;

        _progresso += Time.deltaTime * Mathf.Max(1f, fpsRecebido) * Mathf.Max(0.05f, escalaVelocidade);
        while (_progresso >= 1f)
        {
            _poseAtual = _poseDestino;
            if (_filaPoses.Count > 0)
            {
                _poseDestino = _filaPoses.Dequeue();
                _progresso -= 1f;
            }
            else
            {
                _progresso = 0f;
                _emTransicao = false;
                AplicarPose(_poseAtual);
                return;
            }
        }

        for (int i = 0; i < _juntas.Count; i++)
            _poseInterpolada[i] = Mathf.Lerp(_poseAtual[i], _poseDestino[i], _progresso);

        AplicarPose(_poseInterpolada);
    }

    void OnJointState(JointStateMsg msg)
    {
        if (!_conectado)
        {
            _conectado = true;
            Debug.Log($"[ROS2] Conectado! Recebendo {topicoJuntas} ({msg.name.Length} juntas).");
        }

        if (_juntas.Count == 0) return;

        float[] novaPose = new float[_juntas.Count];
        System.Array.Copy(_temEstadoInicial ? _ultimaPoseEnfileirada : _poseAtual, novaPose, _juntas.Count);

        int n = Mathf.Min(msg.name.Length, msg.position.Length);
        for (int i = 0; i < n; i++)
        {
            if (!_indicePorNome.TryGetValue(msg.name[i], out int idx)) continue;
            // joint1..joint6 chegam em radianos (graus no xDrive); jaw1/jaw2 ja chegam em metros
            novaPose[idx] = _juntas[idx].ab.jointType == ArticulationJointType.PrismaticJoint
                ? (float)msg.position[i]
                : (float)msg.position[i] * Mathf.Rad2Deg;
        }

        if (!_temEstadoInicial)
        {
            _temEstadoInicial = true;
            System.Array.Copy(novaPose, _poseAtual, _juntas.Count);
            System.Array.Copy(novaPose, _poseDestino, _juntas.Count);
            System.Array.Copy(novaPose, _ultimaPoseEnfileirada, _juntas.Count);
            AplicarPose(_poseAtual);
            return;
        }

        if (HouveMudanca(_ultimaPoseEnfileirada, novaPose))
        {
            _ultimaPoseEnfileirada = novaPose;
            _filaPoses.Enqueue(novaPose);
        }
    }

    private static bool HouveMudanca(float[] a, float[] b)
    {
        for (int i = 0; i < a.Length; i++)
        {
            if (Mathf.Abs(a[i] - b[i]) > 1e-5f) return true;
        }
        return false;
    }

    private void AplicarPose(float[] pose)
    {
        for (int i = 0; i < _juntas.Count; i++)
        {
            var ab = _juntas[i].ab;
            if (modoCinematico)
            {
                // jointPosition usa radianos (rotacao) e metros (prismatica), eliminando atraso/aceleracao de mola
                float posRadOuM = ab.jointType == ArticulationJointType.PrismaticJoint
                    ? pose[i]
                    : pose[i] * Mathf.Deg2Rad;
                ab.jointPosition = new ArticulationReducedSpace(posRadOuM);
                ab.jointVelocity = new ArticulationReducedSpace(0f);
            }
            var drive = ab.xDrive;
            drive.target = pose[i];
            ab.xDrive = drive;
        }
    }

    void OnStatus(StringMsg msg)
    {
        Debug.Log($"[ROS2] /manipulador_status: {msg.data}");
    }
}
