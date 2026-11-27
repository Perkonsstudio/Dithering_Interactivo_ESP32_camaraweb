#pragma once
#include "SiavNode.h"
#include "SiavModulation.h"
#include "ofMain.h"
#include "ofxImGui.h"
#include "imgui.h"
#include <vector>
#include <algorithm>

struct GradientStop {
    float pos;
    ofFloatColor color;
};

class ColorGradientNode : public SiavNode, public SiavModulable {
public:
    // SIN ofPixels locales

    std::vector<GradientStop> stops;
    int selectedStopIdx = 0;

    int gradientMode = 0;
    int edgeBehavior = 0;
    int interpCurve  = 0;
    float phaseOffset = 0.0f;
    float frequency   = 1.0f;
    int outputWidth   = 512;
    int outputHeight  = 512;

    ColorGradientNode(int id, int inPin, int outPin)
        : SiavNode(id, "Chroma Gradient", NodeFamily::TEXTURE, inPin, outPin) {
        // parametros que se pueden modular desde el Inspector
        addParam("Fase (Offset)", &phaseOffset, -1.0f, 1.0f);
        addParam("Frecuencia", &frequency, 0.1f, 10.0f);
        stops.push_back({ 0.0f, ofFloatColor(0.05f, 0.05f, 0.1f,  1.0f) });
        stops.push_back({ 0.5f, ofFloatColor(0.55f, 0.2f,  0.85f, 1.0f) });
        stops.push_back({ 1.0f, ofFloatColor(0.1f,  0.9f,  0.85f, 1.0f) });
    }

    float applyEdgeBehavior(float t) {
        t = (t * frequency) + phaseOffset;
        if (edgeBehavior == 0) return ofClamp(t, 0.0f, 1.0f);
        if (edgeBehavior == 1) { t = fmod(t, 1.0f); return (t < 0.0f) ? t + 1.0f : t; }
        float m = fmod(fabs(t), 2.0f);
        return (m > 1.0f) ? 2.0f - m : m;
    }

    ofFloatColor sampleGradient(float rawT) {
        if (stops.empty()) return ofFloatColor(0,0,0,1);
        if (stops.size() == 1) return stops[0].color;
        float t = applyEdgeBehavior(rawT);
        if (t <= stops.front().pos) return stops.front().color;
        if (t >= stops.back().pos)  return stops.back().color;
        for (size_t i = 0; i < stops.size() - 1; i++) {
            if (t >= stops[i].pos && t <= stops[i+1].pos) {
                float span   = stops[i+1].pos - stops[i].pos;
                float localT = (span > 0.00001f) ? (t - stops[i].pos) / span : 0.0f;
                if (interpCurve == 1) localT = localT * localT * (3.0f - 2.0f * localT);
                else if (interpCurve == 2) localT = 0.0f;
                return stops[i].color.getLerped(stops[i+1].color, localT);
            }
        }
        return stops.back().color;
    }

    void process() override {
        bool hasInput = (gradientMode == 3 && inputPixels.isAllocated());
        int w = hasInput ? (int)inputPixels.getWidth()  : outputWidth;
        int h = hasInput ? (int)inputPixels.getHeight() : outputHeight;
        int inCh = hasInput ? inputPixels.getNumChannels() : 0;

        outputPixels.allocate(w, h, OF_IMAGE_COLOR);

        unsigned char*       dst = outputPixels.getData();
        const unsigned char* src = hasInput ? inputPixels.getData() : nullptr;

        for (int y = 0; y < h; y++) {
            float ny = (h > 1) ? (float)y / (h - 1) : 0.0f;
            for (int x = 0; x < w; x++) {
                float nx = (w > 1) ? (float)x / (w - 1) : 0.0f;
                float t  = 0.0f;

                if (hasInput) {
                    int si = (y * w + x) * inCh;
                    float r = src[si] / 255.0f;
                    float g = (inCh > 1) ? src[si+1] / 255.0f : r;
                    float b = (inCh > 2) ? src[si+2] / 255.0f : r;
                    t = 0.299f * r + 0.587f * g + 0.114f * b;
                } else if (gradientMode == 0) { t = nx; }
                  else if (gradientMode == 1) { t = ny; }
                  else if (gradientMode == 2) {
                    float dx = nx - 0.5f, dy = ny - 0.5f;
                    t = sqrt(dx*dx + dy*dy) * 2.0f;
                }

                ofFloatColor col = sampleGradient(t);
                int di = (y * w + x) * 3;
                dst[di]   = (unsigned char)(ofClamp(col.r, 0.0f, 1.0f) * 255.0f);
                dst[di+1] = (unsigned char)(ofClamp(col.g, 0.0f, 1.0f) * 255.0f);
                dst[di+2] = (unsigned char)(ofClamp(col.b, 0.0f, 1.0f) * 255.0f);
            }
        }
    }

    void drawUI() override {
        ImGui::TextColored(ImVec4(0.6f, 0.45f, 0.85f, 1.0f), "Generador & LUT: Chroma Gradient");
        ImGui::Spacing();

        ImDrawList* drawList = ImGui::GetWindowDrawList();
        ImVec2 barPos  = ImGui::GetCursorScreenPos();
        float barWidth = ImGui::GetContentRegionAvail().x;
        float barH     = 28.0f;

        int segs = 64;
        float sw = barWidth / segs;
        for (int i = 0; i < segs; i++) {
            ofFloatColor c0 = sampleGradient((float)i / segs);
            ofFloatColor c1 = sampleGradient((float)(i+1) / segs);
            ImU32 col0 = ImGui::ColorConvertFloat4ToU32(ImVec4(c0.r, c0.g, c0.b, 1));
            ImU32 col1 = ImGui::ColorConvertFloat4ToU32(ImVec4(c1.r, c1.g, c1.b, 1));
            drawList->AddRectFilledMultiColor(
                ImVec2(barPos.x + i*sw,      barPos.y),
                ImVec2(barPos.x + (i+1)*sw+1, barPos.y + barH),
                col0, col1, col1, col0);
        }
        drawList->AddRect(barPos, ImVec2(barPos.x + barWidth, barPos.y + barH), IM_COL32(180,180,180,255));

        ImGui::InvisibleButton("##gb", ImVec2(barWidth, barH));
        if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
            float cx = ofClamp((ImGui::GetMousePos().x - barPos.x) / barWidth, 0.0f, 1.0f);
            stops.push_back({ cx, sampleGradient(cx) });
            std::sort(stops.begin(), stops.end(), [](const GradientStop& a, const GradientStop& b){ return a.pos < b.pos; });
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Doble clic para añadir punto de color");

        ImVec2 mrkOrig = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(barWidth, 18.0f));
        for (int i = 0; i < (int)stops.size(); i++) {
            float cx = mrkOrig.x + stops[i].pos * barWidth;
            float cy = mrkOrig.y + 8.0f;
            bool sel = (i == selectedStopIdx);
            ImU32 fc = ImGui::ColorConvertFloat4ToU32(ImVec4(stops[i].color.r, stops[i].color.g, stops[i].color.b, 1));
            drawList->AddCircleFilled(ImVec2(cx,cy), sel ? 7.0f : 5.5f, fc);
            drawList->AddCircle(ImVec2(cx,cy), sel ? 7.0f : 5.5f, sel ? IM_COL32(255,220,50,255) : IM_COL32(220,220,220,255), 16, 2.0f);
            ImVec2 mouse = ImGui::GetMousePos();
            if (sqrt(pow(mouse.x-cx,2)+pow(mouse.y-cy,2)) < 9.0f && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                selectedStopIdx = i;
            if (sel && ImGui::IsMouseDragging(ImGuiMouseButton_Left) && ImGui::IsWindowFocused()) {
                float np = ofClamp((mouse.x - mrkOrig.x) / barWidth, 0.0f, 1.0f);
                stops[i].pos = np;
                ofFloatColor tc = stops[i].color;
                std::sort(stops.begin(), stops.end(), [](const GradientStop& a, const GradientStop& b){ return a.pos < b.pos; });
                for (int k = 0; k < (int)stops.size(); k++)
                    if (fabs(stops[k].pos - np) < 0.0001f && stops[k].color == tc) { selectedStopIdx = k; break; }
            }
        }

        ImGui::Separator(); ImGui::Spacing();
        if (selectedStopIdx >= 0 && selectedStopIdx < (int)stops.size()) {
            ImGui::Text("Punto #%d", selectedStopIdx + 1);
            float ca[3] = { stops[selectedStopIdx].color.r, stops[selectedStopIdx].color.g, stops[selectedStopIdx].color.b };
            if (ImGui::ColorEdit3("Color", ca))
                stops[selectedStopIdx].color.set(ca[0], ca[1], ca[2], 1.0f);
            if (ImGui::SliderFloat("Posicion", &stops[selectedStopIdx].pos, 0.0f, 1.0f, "%.3f"))
                std::sort(stops.begin(), stops.end(), [](const GradientStop& a, const GradientStop& b){ return a.pos < b.pos; });
            if (stops.size() > 2 && ImGui::Button("Eliminar Punto", ImVec2(-1, 24))) {
                stops.erase(stops.begin() + selectedStopIdx);
                selectedStopIdx = ofClamp(selectedStopIdx - 1, 0, (int)stops.size() - 1);
            }
        }

        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        const char* modes[]  = { "Lineal Horizontal", "Lineal Vertical", "Radial Centro", "Remapear Entrada (LUT)" };
        const char* curves[] = { "Lineal", "Suave (Smooth)", "Escalonado (Hard)" };
        const char* edges[]  = { "Fijar (Clamp)", "Repetir (Repeat)", "Espejo (Mirror)" };
        ImGui::Combo("Modo", &gradientMode, modes, 4);
        ImGui::Combo("Interpolacion", &interpCurve, curves, 3);
        ImGui::Combo("Bordes", &edgeBehavior, edges, 3);
        ImGui::SliderFloat("Fase (Offset)", &phaseOffset, -1.0f, 1.0f, "%.2f");
        ImGui::SliderFloat("Frecuencia", &frequency, 0.1f, 10.0f, "%.2f");
    }
};
