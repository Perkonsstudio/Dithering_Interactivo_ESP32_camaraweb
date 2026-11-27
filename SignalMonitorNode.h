#pragma once
#include "SiavNode.h"
#include "SiavChannelBus.h"
#include "ofMain.h"
#include "ofxImGui.h"
#include "imgui.h"
#include <vector>
#include <string>
#include <map>
#include <deque>
#include <cmath>
#include <algorithm>

// ============================================================
//  SignalMonitorNode — visor de canales estilo TouchDesigner
//
//  Muestra en el Inspector:
//   - la señal que llega por el cable (canal "in")
//   - los canales publicados en SiavChannelBus (ej. "serial/...")
//  Modos: Valores (barras) o Trail (gráfica en el tiempo).
//  La señal del cable pasa intacta a la salida.
// ============================================================

class SignalMonitorNode : public SiavNode {
public:
    static constexpr int HISTORY = 180;   // ~3 s a 60 fps

    struct Track {
        std::deque<float> hist;
        float value = 0.0f;
        float minV = 0.0f, maxV = 1.0f;
        float peak = 0.0f;
        float hz = 0.0f;
        uint64_t lastRx = 0;
    };
    std::map<std::string, Track> tracks;

    // Parámetros
    int   mode = 0;            // 0 = Valores, 1 = Trail
    float gain = 1.0f;
    bool  autoRange = true;
    float manMin = 0.0f, manMax = 1.0f;
    bool  showInput = true;
    char  filtro[64] = "";     // muestra solo canales que empiecen con esto

    // Para saber si la señal del cable cambia (si no cambia, no "llega" nada)
    float lastIn = 0.0f;
    std::deque<uint64_t> inChanges;
    uint64_t lastInChange = 0;

    SignalMonitorNode(int id, int inPin, int outPin)
        : SiavNode(id, "Signal Monitor", NodeFamily::CHANEL, inPin, outPin) {}

    void process() override {
        uint64_t now = ofGetElapsedTimeMillis();

        // 1) señal del cable
        float v = inputNumericData;
        if (v != lastIn) {
            lastIn = v;
            lastInChange = now;
            inChanges.push_back(now);
        }
        while (!inChanges.empty() && now - inChanges.front() > 1000) inChanges.pop_front();
        if (showInput) {
            Track& t = tracks["in"];
            t.hz = (float)inChanges.size();
            t.lastRx = lastInChange;
            pushSample(t, v);
        }

        // 2) canales del bus
        std::string pref(filtro);
        for (auto& kv : SiavChannelBus::get().snapshot()) {
            if (!pref.empty() && kv.first.rfind(pref, 0) != 0) continue;
            Track& t = tracks[kv.first];
            bool fresco = now - kv.second.lastRx < 1000;
            t.hz = fresco ? kv.second.hz : 0.0f;
            t.lastRx = kv.second.lastRx;
            pushSample(t, kv.second.value);
        }

        outputNumericData = v;   // pass-through
    }

    void drawUI() override {
        uint64_t now = ofGetElapsedTimeMillis();

        // ---- Encabezado: puntito general + Hz del canal más rápido ----
        float maxHz = 0.0f;
        for (auto& kv : tracks) maxHz = std::max(maxHz, kv.second.hz);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 p = ImGui::GetCursorScreenPos();
        float lh = ImGui::GetTextLineHeight();
        dl->AddCircleFilled(ImVec2(p.x + 6, p.y + lh * 0.5f), 5.0f,
                            maxHz > 0 ? IM_COL32(60, 220, 90, 255) : IM_COL32(90, 90, 90, 255));
        ImGui::Dummy(ImVec2(14, lh));
        ImGui::SameLine();
        ImGui::Text("Signal Monitor  |  %d canales  |  %.0f Hz", (int)tracks.size(), maxHz);
        ImGui::Spacing();

        // ---- Controles ----
        // (el Inspector usa todo el ancho, por eso el nombre va dentro del control)
        ImGui::RadioButton("Valores", &mode, 0); ImGui::SameLine();
        ImGui::RadioButton("Trail", &mode, 1);
        ImGui::SliderFloat("##gain", &gain, 1.0f, 100.0f, "Ganancia x%.1f");
        ImGui::Checkbox("Auto-rango", &autoRange);
        ImGui::SameLine();
        ImGui::Checkbox("Mostrar cable (in)", &showInput);
        if (!autoRange)
            ImGui::DragFloatRange2("##rango", &manMin, &manMax, 0.1f, 0.0f, 0.0f, "Min %.2f", "Max %.2f");
        ImGui::InputTextWithHint("##filtro", "Filtro: escribe serial para ver el ESP32", filtro, IM_ARRAYSIZE(filtro));
        if (ImGui::Button("Reset", ImVec2(-1, 22))) tracks.clear();
        ImGui::Separator();

        if (tracks.empty()) {
            ImGui::TextDisabled("Sin señales. Conecta un cable o un nodo que publique canales.");
            return;
        }

        // aviso si el filtro no encuentra nada en el bus
        std::string pref(filtro);
        if (!pref.empty()) {
            bool alguno = false;
            for (auto& kv : tracks) if (kv.first.rfind(pref, 0) == 0) { alguno = true; break; }
            if (!alguno)
                ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.2f, 1.0f),
                    "Ningun canal empieza con '%s'. Conectaste el sensor?", filtro);
        }

        // ---- Canales ----
        int idx = 0;
        for (auto& kv : tracks) {
            if (!showInput && kv.first == "in") continue;
            if (!pref.empty() && kv.first != "in" && kv.first.rfind(pref, 0) != 0) continue;
            if (mode == 0) drawBarRow(kv.first, kv.second, idx, now);
            else           drawTrailRow(kv.first, kv.second, idx, now);
            idx++;
        }
    }

private:
    void pushSample(Track& t, float v) {
        t.value = v;
        t.hist.push_back(v);
        if ((int)t.hist.size() > HISTORY) t.hist.pop_front();

        // pico con caída suave
        float a = std::fabs(v);
        t.peak = (a > t.peak) ? a : t.peak * 0.995f;

        auto mm = std::minmax_element(t.hist.begin(), t.hist.end());
        t.minV = *mm.first;
        t.maxV = *mm.second;
        if (t.maxV - t.minV < 0.001f) t.maxV = t.minV + 1.0f;
    }

    // rango que se usa para dibujar (la ganancia lo hace más chico = barra más larga)
    void rango(const Track& t, float& lo, float& hi) {
        lo = autoRange ? t.minV : manMin;
        hi = autoRange ? t.maxV : manMax;
        if (hi - lo < 0.001f) hi = lo + 1.0f;
        hi = lo + (hi - lo) / gain;
    }

    float rms(const Track& t) {
        if (t.hist.empty()) return 0.0f;
        double s = 0;
        for (float x : t.hist) s += x * x;
        return (float)std::sqrt(s / t.hist.size());
    }

    // nombre corto (sin "serial/")
    std::string corto(const std::string& n) {
        size_t k = n.find_last_of('/');
        std::string s = (k == std::string::npos) ? n : n.substr(k + 1);
        if (s.size() > 14) s = s.substr(0, 13) + "~";
        return s;
    }

    std::string textoValor(const std::string& name, float v) {
        char buf[32];
        // el canal de estado del ESP32 se muestra como letra
        if (name.size() >= 6 && name.compare(name.size() - 6, 6, "estado") == 0) {
            int z = (int)std::round(v);
            snprintf(buf, sizeof(buf), "%s", z == 1 ? "S" : (z == 2 ? "A" : "N"));
        } else {
            snprintf(buf, sizeof(buf), "%.3f", v);
        }
        return buf;
    }

    ImU32 colorCanal(int i) {
        // colores suaves parecidos a TD
        static const ImU32 cols[] = {
            IM_COL32(235, 160, 175, 255), IM_COL32(150, 210, 220, 255),
            IM_COL32(225, 225, 150, 255), IM_COL32(180, 165, 230, 255),
            IM_COL32(160, 220, 160, 255), IM_COL32(240, 190, 130, 255)};
        return cols[i % 6];
    }

    ImU32 colorPunto(const Track& t, uint64_t now) {
        uint64_t age = now - t.lastRx;
        if (t.lastRx == 0 || age > 1000) return IM_COL32(90, 90, 90, 255);   // no llega
        if (age > 250)                   return IM_COL32(230, 190, 50, 255);  // lento
        return IM_COL32(60, 220, 90, 255);                                    // ok
    }

    void tooltip(const std::string& name, Track& t) {
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s\nvalor: %.4f\nmin: %.3f  max: %.3f\npico: %.3f  RMS: %.3f\n%.0f Hz",
                              name.c_str(), t.value, t.minV, t.maxV, t.peak, rms(t), t.hz);
    }

    // Fila estilo TD:  ● valor  nombre  [██████░░░░]
    void drawBarRow(const std::string& name, Track& t, int i, uint64_t now) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 p = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x;
        float h = ImGui::GetTextLineHeight() + 4.0f;

        // puntito
        dl->AddCircleFilled(ImVec2(p.x + 5, p.y + h * 0.5f), 4.0f, colorPunto(t, now));

        // valor alineado a la derecha
        std::string val = textoValor(name, t.value);
        float valX = p.x + 14 + 64 - ImGui::CalcTextSize(val.c_str()).x;
        dl->AddText(ImVec2(valX, p.y + 2), IM_COL32(230, 230, 230, 255), val.c_str());

        // nombre
        dl->AddText(ImVec2(p.x + 86, p.y + 2), IM_COL32(200, 200, 200, 255), corto(name).c_str());

        // barra
        float x0 = p.x + 190.0f, x1 = p.x + w - 2.0f;
        if (x1 - x0 < 40.0f) x0 = x1 - 40.0f;
        float lo, hi; rango(t, lo, hi);
        float n = ofClamp((t.value - lo) / (hi - lo), 0.0f, 1.0f);
        dl->AddRectFilled(ImVec2(x0, p.y + 2), ImVec2(x1, p.y + h - 2), IM_COL32(55, 55, 60, 255));
        dl->AddRectFilled(ImVec2(x0, p.y + 2), ImVec2(x0 + (x1 - x0) * n, p.y + h - 2), colorCanal(i));
        // marca del pico
        float pn = ofClamp((t.peak - lo) / (hi - lo), 0.0f, 1.0f);
        float px = x0 + (x1 - x0) * pn;
        dl->AddLine(ImVec2(px, p.y + 2), ImVec2(px, p.y + h - 2), IM_COL32(255, 255, 255, 160), 1.5f);

        ImGui::Dummy(ImVec2(w, h));
        tooltip(name, t);
    }

    // Trail: nombre, valor, Hz y la gráfica
    void drawTrailRow(const std::string& name, Track& t, int i, uint64_t now) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 p = ImGui::GetCursorScreenPos();
        float lh = ImGui::GetTextLineHeight();
        dl->AddCircleFilled(ImVec2(p.x + 5, p.y + lh * 0.5f), 4.0f, colorPunto(t, now));
        ImGui::Dummy(ImVec2(12, lh));
        ImGui::SameLine();
        ImGui::Text("%s  %s   %.0f Hz   RMS %.3f", corto(name).c_str(),
                    textoValor(name, t.value).c_str(), t.hz, rms(t));

        std::vector<float> buf(t.hist.begin(), t.hist.end());
        float lo, hi; rango(t, lo, hi);
        ImGui::PushStyleColor(ImGuiCol_PlotLines, ImGui::ColorConvertU32ToFloat4(colorCanal(i)));
        ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.12f, 0.12f, 0.14f, 1.0f));
        ImGui::PushID(name.c_str());
        ImGui::PlotLines("##trail", buf.data(), (int)buf.size(), 0, nullptr, lo, hi, ImVec2(-1, 45));
        ImGui::PopID();
        ImGui::PopStyleColor(2);
        tooltip(name, t);
        ImGui::Spacing();
    }
};
