#pragma once
#include "ofMain.h"
#include "ofxImGui.h"
#include "imgui.h"
#include "SiavChannelBus.h"
#include <vector>
#include <string>

// ============================================================
//  SiavModulation.h  —  Parámetros modulables (estilo TD export)
//
//  Cualquier nodo puede heredar de SiavModulable y registrar sus
//  parámetros con addParam(). Después, desde el Inspector, cada
//  parámetro puede "escuchar" una señal:
//    - "in"  = el número que llega por el cable
//    - o cualquier canal del SiavChannelBus (ej. "serial3/norm")
//  La señal se mapea de [entrada min, max] a [salida min, max],
//  con un suavizado opcional (como un Lag CHOP).
//
//  No modifica SiavNode: NodeCanvas e Inspector lo detectan con
//  dynamic_pointer_cast<SiavModulable>.
// ============================================================

struct SiavParam {
    std::string name;
    float* f = nullptr;        // apunta a la variable real del nodo
    int*   i = nullptr;
    float minV = 0.0f, maxV = 1.0f;   // límites del parámetro

    bool  activo = false;
    std::string canal = "in";         // fuente de la señal
    float inMin = 0.0f, inMax = 1.0f; // rango que se espera de la señal
    float outMin = 0.0f, outMax = 1.0f; // rango al que se lleva el parámetro
    float suavizado = 0.0f;           // 0 = sin suavizar, 0.95 = muy lento
    float estado = 0.0f;              // señal ya normalizada y suavizada (0–1)
    float ultimaSenal = 0.0f;         // para mostrar en la UI
    bool  aprendiendo = false;        // ajusta inMin/inMax con lo que va llegando
    bool  primerDato = true;
};

class SiavModulable {
public:
    virtual ~SiavModulable() {}
    std::vector<SiavParam> params;

    void addParam(const std::string& name, float* v, float mn, float mx) {
        SiavParam p; p.name = name; p.f = v; p.minV = mn; p.maxV = mx;
        p.outMin = mn; p.outMax = mx;
        params.push_back(p);
    }
    void addParam(const std::string& name, int* v, int mn, int mx) {
        SiavParam p; p.name = name; p.i = v; p.minV = (float)mn; p.maxV = (float)mx;
        p.outMin = (float)mn; p.outMax = (float)mx;
        params.push_back(p);
    }

    // Se llama en NodeCanvas justo antes de process()
    void applyModulation(float valorCable) {
        for (auto& p : params) {
            if (!p.activo) continue;

            float s = 0.0f;
            if (p.canal == "in") s = valorCable;
            else if (!SiavChannelBus::get().getValue(p.canal, s)) continue; // canal no existe (aún)
            p.ultimaSenal = s;

            // modo aprender: el rango de entrada crece hasta cubrir la señal
            if (p.aprendiendo) {
                if (p.primerDato) { p.inMin = s; p.inMax = s; p.primerDato = false; }
                p.inMin = std::min(p.inMin, s);
                p.inMax = std::max(p.inMax, s);
            }

            float rango = p.inMax - p.inMin;
            float n = (std::fabs(rango) > 1e-6f) ? (s - p.inMin) / rango : 0.0f;
            n = ofClamp(n, 0.0f, 1.0f);
            p.estado = p.estado * p.suavizado + n * (1.0f - p.suavizado);

            float v = ofLerp(p.outMin, p.outMax, p.estado);
            v = ofClamp(v, std::min(p.minV, p.maxV), std::max(p.minV, p.maxV));
            if (p.f) *p.f = v;
            if (p.i) *p.i = (int)std::round(v);
        }
    }

    // Se llama en el Inspector después de drawUI()
    void drawModulationUI() {
        if (params.empty()) return;
        ImGui::Spacing();
        ImGui::Separator();
        if (!ImGui::CollapsingHeader("Modulacion (canal -> parametro)", ImGuiTreeNodeFlags_DefaultOpen))
            return;

        std::vector<std::string> fuentes = { "in" };
        for (auto& n : SiavChannelBus::get().names()) fuentes.push_back(n);

        for (size_t k = 0; k < params.size(); k++) {
            SiavParam& p = params[k];
            ImGui::PushID((int)k);

            ImGui::Checkbox("##on", &p.activo);
            ImGui::SameLine();
            float actual = p.f ? *p.f : (p.i ? (float)*p.i : 0.0f);
            if (p.activo) ImGui::TextColored(ImVec4(0.3f, 0.9f, 0.5f, 1.0f), "~ %s  = %.2f", p.name.c_str(), actual);
            else          ImGui::Text("%s  = %.2f", p.name.c_str(), actual);

            if (p.activo) {
                ImGui::Indent(18.0f);

                // fuente de la señal
                if (ImGui::BeginCombo("##fuente", ("Fuente: " + p.canal).c_str())) {
                    for (auto& nombre : fuentes) {
                        bool sel = (nombre == p.canal);
                        if (ImGui::Selectable(nombre.c_str(), sel)) p.canal = nombre;
                    }
                    ImGui::EndCombo();
                }

                ImGui::Text("Señal: %.3f", p.ultimaSenal);
                ImGui::DragFloatRange2("##entrada", &p.inMin, &p.inMax, 0.01f, 0.0f, 0.0f, "Entrada min %.2f", "max %.2f");
                ImGui::DragFloatRange2("##salida", &p.outMin, &p.outMax,
                                       (p.maxV - p.minV) / 200.0f, p.minV, p.maxV, "Salida min %.2f", "max %.2f");
                ImGui::SliderFloat("##suav", &p.suavizado, 0.0f, 0.95f, "Suavizado %.2f");
                // mueve la mano / deja correr el oscilador mientras aprende
                if (ImGui::Checkbox("Aprender rango de entrada", &p.aprendiendo) && p.aprendiendo)
                    p.primerDato = true;

                // barrita con el valor modulado
                ImDrawList* dl = ImGui::GetWindowDrawList();
                ImVec2 a = ImGui::GetCursorScreenPos();
                float w = ImGui::GetContentRegionAvail().x;
                dl->AddRectFilled(a, ImVec2(a.x + w, a.y + 6), IM_COL32(55, 55, 60, 255));
                dl->AddRectFilled(a, ImVec2(a.x + w * p.estado, a.y + 6), IM_COL32(60, 200, 110, 255));
                ImGui::Dummy(ImVec2(w, 8));

                ImGui::Unindent(18.0f);
            }
            ImGui::PopID();
        }
        ImGui::TextDisabled("Con ~ activo, el slider de arriba lo controla la señal.");
    }
};
