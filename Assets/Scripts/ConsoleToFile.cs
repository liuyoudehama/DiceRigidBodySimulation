using UnityEngine;
using System.IO;

public class ConsoleToFile : MonoBehaviour
{
    string logFilePath;

    void Awake()
    {
        string projectPath = Application.dataPath;
        string rootPath = Directory.GetParent(projectPath).FullName;
        string logsFolder = Path.Combine(rootPath, "Logs");
        if (!Directory.Exists(logsFolder))
        {
            Directory.CreateDirectory(logsFolder);
        }

        string now = System.DateTime.Now.ToString("yyyy-MM-dd_HH-mm-ss");
        logFilePath = Path.Combine(logsFolder, $"console_log_{now}.txt");

        Application.logMessageReceived += OnLogMessageReceived;
        Debug.Log("filepath: " + logFilePath);
    }

    void OnLogMessageReceived(string logString, string stackTrace, LogType type)
    {
        string logEntry = System.DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss") +
                          " [" + type.ToString() + "] " +
                          logString + "\n";
        File.AppendAllText(logFilePath, logEntry);
    }

    void OnDestroy()
    {
        Application.logMessageReceived -= OnLogMessageReceived;
    }
}
