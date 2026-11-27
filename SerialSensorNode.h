#pragma once
#include "SiavNode.h"
#include "SiavChannelBus.h"
#include "ofMain.h"
#include "ofxImGui.h"
#include "imgui.h"
#include <vector>
#include <string>
#include <algorithm>
#include <atomic>
#include <mutex>
#include <sstream>

// ============================================================
//  SerialSensorNode — lee el ESP32 (HC-SR04) por puerto serie
//  Formato del firmware: t_ms,d_cruda,d_mediana,d_filtrada,estado
//  Salida por el cable: distancia normalizada 0–1
//  Canales en el bus:   serial<id>/d_cruda, d_mediana, d_filtrada, estado, norm
// ============================================================

// En Windows openFrameworks lista "USB-SERIAL CH340 (COM7)", pero para abrir
// el puerto necesita solo "COM7" (y en mayusculas). Esta funcion lo limpia.
inline std::string normalizarPuerto(std::string s) {
    size_t a = s.rfind("(COM");
    if (a != std::string::npos) {
        size_t b = s.find(')', a);
        if (b != std::string::npos) s = s.substr(a + 1, b - a - 1);
    }
    // quitar espacios al inicio y al final
    size_t i = s.find_first_not_of(" \t");
    size_t j = s.find_last_not_of(" \t");
    s = (i == std::string::npos) ? "" : s.substr(i, j - i + 1);
    // "com7" -> "COM7" (solo si empieza con com; en Mac/Linux son rutas /dev/...)
    if (s.size() >= 3 && (s[0] == 'c' || s[0] == 'C') && (s[1] == 'o' || s[1] == 'O') && (s[2] == 'm' || s[2] == 'M'))
        for (auto& ch : s) ch = (char)toupper((unsigned char)ch);
    return s;
}

class SerialThreadWorker : public ofThread {
public:
    ofSerial serial;
    std::string portName = "";
    int baudRate = 115200;
    std::atomic<bool> isConnected{false};

    // Valores atómicos thread-safe hacia la UI
    std::atomic<float> rawCm{0.0f};
    std::atomic<float> medianCm{0.0f};
    std::atomic<float> filteredCm{0.0f};
    std::atomic<int> zoneCode{0};          // 0: N (neutro), 1: S (salto), 2: A (agachado)
    std::atomic<uint64_t> lastRxMs{0};     // cuándo llegó la última línea válida
    std::atomic<int> lineCount{0};         // líneas válidas recibidas
    std::atomic<int> badLines{0};          // líneas que no se pudieron leer

    std::vector<float> medianWindow;
    static constexpr size_t WINDOW_SIZE = 5;
    float emaAlpha = 0.25f;
    float lastFiltered = 0.0f;
    std::string lineBuffer = "";

    // última línea cruda (para ver qué está llegando)
    std::mutex lineMtx;
    std::string lastLine = "";

    bool connect(const std::string& port, int baud) {
        disconnect();
        portName = normalizarPuerto(port);
        baudRate = baud;
        lineCount = 0; badLines = 0; lastRxMs = 0;
        { std::lock_guard<std::mutex> l(lineMtx); lastLine = ""; }
        if (serial.setup(portName, baudRate)) {
            serial.flush();
            isConnected = true;
            startThread();
            return true;
        }
        return false;
    }

    void disconnect() {
        if (isThreadRunning()) {
            waitForThread(true, 1000);
        }
        if (isConnected) {
            serial.close();
            isConnected = false;
        }
    }

    std::string getLastLine() {
        std::lock_guard<std::mutex> l(lineMtx);
        return lastLine;
    }

    void threadedFunction() override {
        while (isThreadRunning()) {
            if (!isConnected) {
                sleep(50);
                continue;
            }

            while (serial.available() > 0) {
                int byteRead = serial.readByte();
                if (byteRead == OF_SERIAL_NO_DATA || byteRead == OF_SERIAL_ERROR) break;

                char c = static_cast<char>(byteRead);
                if (c == '\n' || c == '\r') {
                    if (!lineBuffer.empty()) {
                        {
                            std::lock_guard<std::mutex> l(lineMtx);
                            lastLine = lineBuffer;
                        }
                        parseSerialLine(lineBuffer);
                        lineBuffer.clear();
                    }
                } else {
                    lineBuffer += c;
                    if (lineBuffer.size() > 256) lineBuffer.clear(); // basura sin salto de línea
                }
            }
            sleep(4); // ~250 Hz de sondeo sin saturar CPU
        }
    }

private:
    void parseSerialLine(const std::string& line) {
        // Formatos soportados:
        //   firmware de la práctica: "t_ms,d_cruda,d_mediana,d_filtrada,estado"  (5 campos)
        //   CSV corto:               "d_cruda,d_mediana,d_filtrada,estado"
        //   simple:                  "24.5"
        if (line.empty() || line[0] == '#') return;   // encabezado del firmware

        std::vector<std::string> tokens;
        std::stringstream ss(line);
        std::string item;
        while (std::getline(ss, item, ',')) tokens.push_back(item);
        if (tokens.empty()) return;

        // Con 5 campos el primero es el tiempo (t_ms), lo saltamos
        size_t o = (tokens.size() >= 5) ? 1 : 0;
        size_t n = tokens.size() - o;

        try {
            float raw = std::stof(tokens[o]);

            if (n >= 3) {
                // El ESP32 ya envía los valores filtrados.
                // La cruda puede venir en 0 (sin eco) y aun así la filtrada es válida.
                rawCm = raw;
                medianCm = std::stof(tokens[o + 1]);
                filteredCm = std::stof(tokens[o + 2]);
            } else {
                if (raw <= 0.0f || raw > 400.0f) return; // fuera del rango físico del HC-SR04
                rawCm = raw;
                // Filtrado local en C++ (Mediana + EMA)
                medianWindow.push_back(raw);
                if (medianWindow.size() > WINDOW_SIZE) medianWindow.erase(medianWindow.begin());
                std::vector<float> sorted = medianWindow;
                std::sort(sorted.begin(), sorted.end());
                float med = sorted[sorted.size() / 2];
                medianCm = med;
                if (lastFiltered == 0.0f) lastFiltered = med;
                lastFiltered = emaAlpha * med + (1.0f - emaAlpha) * lastFiltered;
                filteredCm = lastFiltered;
            }

            // Estado (N / S / A): lo manda el ESP32 en el último campo
            float d = filteredCm.load();
            if (n >= 4 && !tokens[o + 3].empty()) {
                char st = tokens[o + 3][0];
                if (st == 'A' || st == 'a') zoneCode = 2;
                else if (st == 'S' || st == 's') zoneCode = 1;
                else zoneCode = 0;
            } else {
                // sin estado del ESP32: umbrales de la práctica
                if (d < 10.0f) zoneCode = 2;       // agachado
                else if (d > 32.0f) zoneCode = 1;  // salto
                else zoneCode = 0;                 // neutro
            }

            lastRxMs = ofGetElapsedTimeMillis();
            lineCount++;
        } catch (...) {
            badLines++;  // trama corrupta (normal al abrir el puerto)
        }
    }
};

class SerialSensorNode : public SiavNode {
public:
    SerialThreadWorker worker;

    char portBuf[32] = "";
    int baudIdx = 3;                 // 115200 por defecto
    float dMin = 10.0f;              // Distancia cercana (cm)
    float dMax = 80.0f;              // Distancia lejana (cm)
    bool invertNorm = true;          // true: más cerca = 1.0

    // Salidas públicas
    float rawDistance = 0.0f;
    float medianDistance = 0.0f;
    float filteredDistance = 0.0f;
    float normalizedDistance = 0.0f;
    std::string zoneState = "N";

    std::vector<std::string> availablePorts;
    int portIdx = -1;
    std::string errorMsg = "";
    uint64_t connectTime = 0;

    // para calcular los Hz reales
    int lastCount = 0;
    uint64_t lastHzTime = 0;
    float hz = 0.0f;

    SerialSensorNode(int id, int inPin, int outPin)
        : SiavNode(id, "ESP32 Ultrasonic", NodeFamily::CHANEL, inPin, outPin) {
        refreshPorts();
    }

    ~SerialSensorNode() {
        worker.disconnect();
        SiavChannelBus::get().removePrefix(prefijo());
    }

    // nombre de los canales en el bus, ej. "serial3/d_filtrada"
    std::string prefijo() const { return "serial" + ofToString(id) + "/"; }

    void refreshPorts() {
        availablePorts.clear();
        ofSerial temp;
        for (auto& d : temp.getDeviceList())
            availablePorts.push_back(d.getDeviceName());
        // si hay puertos y no hemos elegido uno, tomamos el último (suele ser el ESP32)
        if (!availablePorts.empty() && portBuf[0] == '\0') {
            portIdx = (int)availablePorts.size() - 1;
            std::string corto = normalizarPuerto(availablePorts[portIdx]);
            strncpy(portBuf, corto.c_str(), sizeof(portBuf) - 1);
        }
    }

    void process() override {
        uint64_t now = ofGetElapsedTimeMillis();
        uint64_t rx = worker.lastRxMs.load();
        bool hayDatos = worker.isConnected && rx > 0;

        // Hz: líneas recibidas por segundo
        if (now - lastHzTime >= 1000) {
            int c = worker.lineCount.load();
            hz = (float)(c - lastCount) * 1000.0f / (float)(now - lastHzTime);
            lastCount = c;
            lastHzTime = now;
        }

        if (!hayDatos) {
            // sin datos no mandamos nada raro por el cable
            outputNumericData = 0.0f;
            return;
        }

        rawDistance = worker.rawCm.load();
        medianDistance = worker.medianCm.load();
        filteredDistance = worker.filteredCm.load();
        int z = worker.zoneCode.load();
        zoneState = (z == 2) ? "A" : ((z == 1) ? "S" : "N");

        // Normalización [0.0, 1.0]
        float clamped = ofClamp(filteredDistance, dMin, dMax);
        float norm = (dMax - dMin > 0.001f) ? (clamped - dMin) / (dMax - dMin) : 0.0f;
        if (invertNorm) norm = 1.0f - norm;
        normalizedDistance = norm;
        outputNumericData = normalizedDistance;

        // Publicar canales para el Signal Monitor y la modulación
        auto& bus = SiavChannelBus::get();
        std::string p = prefijo();
        bus.set(p + "d_cruda",    rawDistance,        rx);
        bus.set(p + "d_mediana",  medianDistance,     rx);
        bus.set(p + "d_filtrada", filteredDistance,   rx);
        bus.set(p + "estado",     (float)z,           rx);
        bus.set(p + "norm",       normalizedDistance, rx);
    }

    void drawUI() override {
        static const char* bauds[] = { "9600", "38400", "57600", "115200", "230400" };
        uint64_t now = ofGetElapsedTimeMillis();

        ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.45f, 1.0f), "Sensor Ultrasonico (ESP32)");
        ImGui::Spacing();

        // ---- Estado ----
        bool conectado = worker.isConnected;
        uint64_t rx = worker.lastRxMs.load();
        if (!conectado) {
            ImGui::TextColored(ImVec4(0.9f, 0.3f, 0.3f, 1.0f), "Estado: Desconectado");
        } else if (rx == 0 || now - rx > 1000) {
            ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.2f, 1.0f), "Estado: Puerto abierto, sin datos");
            if (now - connectTime > 2000)
                ImGui::TextWrapped("Revisa que el ESP32 tenga el firmware cargado y que la velocidad sea 115200.");
        } else {
            ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.3f, 1.0f), "Estado: Recibiendo  (%s, %.0f Hz)",
                               worker.portName.c_str(), hz);
        }
        if (!errorMsg.empty())
            ImGui::TextColored(ImVec4(0.95f, 0.4f, 0.4f, 1.0f), "%s", errorMsg.c_str());

        ImGui::Separator();

        // ---- Puerto ----
        ImGui::TextDisabled("Puerto");
        if (availablePorts.empty()) {
            ImGui::TextWrapped("No se detectaron puertos. Conecta el ESP32 y dale a Detectar, o escribe el COM a mano.");
        } else {
            const char* preview = (portIdx >= 0 && portIdx < (int)availablePorts.size())
                                  ? availablePorts[portIdx].c_str() : "elige un puerto";
            if (ImGui::BeginCombo("##puertos", preview)) {
                for (int i = 0; i < (int)availablePorts.size(); i++) {
                    if (ImGui::Selectable(availablePorts[i].c_str(), i == portIdx)) {
                        portIdx = i;
                        std::string corto = normalizarPuerto(availablePorts[i]);
                        strncpy(portBuf, corto.c_str(), sizeof(portBuf) - 1);
                    }
                }
                ImGui::EndCombo();
            }
        }
        ImGui::InputTextWithHint("##com", "o escribe el puerto, ej. COM6", portBuf, IM_ARRAYSIZE(portBuf));
        if (ImGui::Button("Detectar puertos", ImVec2(-1, 24))) refreshPorts();

        ImGui::TextDisabled("Velocidad (baud)");
        ImGui::Combo("##baud", &baudIdx, bauds, 5);

        ImGui::Spacing();
        if (!conectado) {
            if (ImGui::Button("Conectar ESP32", ImVec2(-1, 32))) {
                errorMsg = "";
                std::string puerto(portBuf);
                puerto = normalizarPuerto(puerto);
                if (puerto.empty()) {
                    errorMsg = "Escribe o elige un puerto primero.";
                } else if (worker.connect(puerto, std::stoi(bauds[baudIdx]))) {
                    connectTime = now;
                } else {
                    errorMsg = "No se pudo abrir " + puerto + ". Puede estar ocupado (Monitor Serie de "
                               "Arduino, puente_dino.py) o no existir. Revisa la consola.";
                }
            }
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.2f, 0.2f, 1.0f));
            if (ImGui::Button("Desconectar", ImVec2(-1, 32))) {
                worker.disconnect();
                SiavChannelBus::get().removePrefix(prefijo());
            }
            ImGui::PopStyleColor();
        }

        // ---- Lo que está llegando ----
        if (conectado) {
            ImGui::TextDisabled("Ultima linea recibida");
            std::string ultima = worker.getLastLine();
            ImGui::Text("%s", ultima.empty() ? "(nada aun)" : ultima.c_str());
            ImGui::TextDisabled("Lineas OK: %d   con error: %d", worker.lineCount.load(), worker.badLines.load());
        }

        ImGui::Separator();

        // ---- Normalización ----
        ImGui::SliderFloat("##dmin", &dMin, 2.0f, 50.0f, "Dist. min %.1f cm");
        ImGui::SliderFloat("##dmax", &dMax, 20.0f, 200.0f, "Dist. max %.1f cm");
        ImGui::Checkbox("Invertir (cerca = 1.0)", &invertNorm);

        ImGui::Separator();
        ImGui::Text("Cruda: %.1f cm | Filtrada: %.1f cm", rawDistance, filteredDistance);
        ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.2f, 1.0f), "Normalizada: %.3f | Zona: [%s]",
                           normalizedDistance, zoneState.c_str());
        ImGui::TextDisabled("Canales en el bus: %s...", prefijo().c_str());
    }
};
