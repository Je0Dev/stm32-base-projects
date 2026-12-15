using System;
using System.Net;
using System.Net.Sockets;
using System.Text;
using UnityEngine;

[RequireComponent(typeof(AudioSource))]
[RequireComponent(typeof(AudioLowPassFilter))]
public class JLabStm32Controller : MonoBehaviour
{
    [Header("UDP Settings")]
    [SerializeField] private int port = 5007;

    [Header("Audio Output (Plays to Paired JLab Earbuds)")]
    [SerializeField] private AudioClip optionalAudioClip;
    [SerializeField, Range(0f, 1f)] private float baseVolume = 0.7f;

    [Header("Live Status (Read-Only)")]
    public int currentMode = 0;
    public int packetsReceived = 0;

    private static readonly string[] ModeNames =
    {
        "0: Normal Stereo",
        "1: Muffled (Low-Pass 450 Hz)",
        "2: Left / Right Pan Sweep",
        "3: Muted"
    };

    private UdpClient client;
    private AudioSource audioSource;
    private AudioLowPassFilter lowPass;
    private Renderer targetRenderer;
    private string status = "Waiting for STM32";

    void OnEnable()
    {
        Application.runInBackground = true;

        audioSource = GetComponent<AudioSource>();
        lowPass = GetComponent<AudioLowPassFilter>();
        targetRenderer = GetComponent<Renderer>();

        audioSource.loop = true;
        audioSource.playOnAwake = false;
        audioSource.clip = optionalAudioClip != null ? optionalAudioClip : CreateTestPulseClip();
        audioSource.Play();

        ApplyMode(0);

        try
        {
            client = new UdpClient(new IPEndPoint(IPAddress.Loopback, port));
            client.Client.Blocking = false;
            status = "Listening on 127.0.0.1:" + port;
            Debug.Log("[JLabStm32Controller] " + status);
        }
        catch (Exception ex)
        {
            client?.Close();
            client = null;
            status = "Port error: " + ex.Message;
            Debug.LogError("[JLabStm32Controller] " + status);
        }
    }

    void Update()
    {
        if (client != null)
        {
            ReceivePackets();
        }

        // Optional keyboard shortcut to test JLab audio even before pressing B1
        if (Input.GetKeyDown(KeyCode.Space))
        {
            ApplyMode((currentMode + 1) % 4);
            status = "Switched via Spacebar";
        }

        // In Mode 2, continuously sweep audio between Left and Right JLab earbuds
        if (currentMode == 2 && audioSource != null)
        {
            audioSource.panStereo = Mathf.Sin(Time.unscaledTime * 2.5f);
        }
    }

    void ReceivePackets()
    {
        for (int i = 0; i < 64; i++)
        {
            if (client.Available <= 0) break;

            IPEndPoint sender = new IPEndPoint(IPAddress.Any, 0);
            byte[] data;
            try
            {
                data = client.Receive(ref sender);
            }
            catch (SocketException ex)
            {
                if (ex.SocketErrorCode == SocketError.WouldBlock) break;
                Debug.LogWarning("[JLabStm32Controller] UDP error: " + ex.Message);
                break;
            }

            string msg = Encoding.UTF8.GetString(data).Trim();
            if (msg.StartsWith("MODE:") && int.TryParse(msg.Substring(5), out int parsedMode))
            {
                packetsReceived++;
                status = "Receiving from STM32";
                ApplyMode(Mathf.Clamp(parsedMode, 0, 3));
                Debug.Log($"[JLabStm32Controller] PKT #{packetsReceived} -> {ModeNames[currentMode]}");
            }
        }
    }

    void ApplyMode(int mode)
    {
        currentMode = mode;

        switch (mode)
        {
            case 0: // Normal Stereo
                audioSource.volume = baseVolume;
                audioSource.panStereo = 0f;
                lowPass.cutoffFrequency = 22000f;
                SetObjectColor(Color.green);
                break;

            case 1: // Muffled / Low-Pass Filter
                audioSource.volume = baseVolume;
                audioSource.panStereo = 0f;
                lowPass.cutoffFrequency = 450f;
                SetObjectColor(Color.cyan);
                break;

            case 2: // Left/Right Pan Sweep
                audioSource.volume = baseVolume;
                lowPass.cutoffFrequency = 22000f;
                SetObjectColor(Color.yellow);
                break;

            case 3: // Muted
                audioSource.volume = 0f;
                audioSource.panStereo = 0f;
                lowPass.cutoffFrequency = 22000f;
                SetObjectColor(Color.red);
                break;
        }
    }

    void SetObjectColor(Color c)
    {
        if (targetRenderer != null)
        {
            targetRenderer.material.color = c;
        }
    }

    // Generates a 1-second rhythmic harmonic pulse with bright overtones so the low-pass filter is clearly audible
    AudioClip CreateTestPulseClip()
    {
        int sampleRate = 44100;
        int sampleCount = sampleRate;
        float[] samples = new float[sampleCount];

        for (int i = 0; i < sampleCount; i++)
        {
            float t = (float)i / sampleRate;
            float env = (t < 0.25f) ? Mathf.Sin((t / 0.25f) * Mathf.PI) : 0f;
            float wave =
            0.45f * Mathf.Sin(2f * Mathf.PI * 220f * t) +
            0.30f * Mathf.Sin(2f * Mathf.PI * 440f * t) +
            0.20f * Mathf.Sin(2f * Mathf.PI * 880f * t) +
            0.15f * Mathf.Sin(2f * Mathf.PI * 1320f * t);

            samples[i] = wave * env * 0.5f;
        }

        AudioClip clip = AudioClip.Create("JLabTestPulse", sampleCount, 1, sampleRate, false);
        clip.SetData(samples, 0);
        return clip;
    }

    void OnGUI()
    {
        // Positioned below HeartRateReceiver's box (y = 124) so both can be visible together
        GUI.Box(new Rect(12, 124, 330, 115), "STM32 -> JLAB AUDIO DEMO");
        GUI.Label(new Rect(24, 152, 305, 24), "Mode: " + ModeNames[currentMode]);
        GUI.Label(new Rect(24, 176, 305, 24), "Status: " + status);
        GUI.Label(new Rect(24, 200, 305, 24),
                  $"Vol: {audioSource.volume:F1} | Pan: {audioSource.panStereo:F2} | LPF: {lowPass.cutoffFrequency:F0} Hz");
    }

    void OnDisable()
    {
        client?.Close();
        client = null;
        if (audioSource != null) audioSource.Stop();
    }
}
