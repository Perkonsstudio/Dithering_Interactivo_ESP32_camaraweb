#pragma once
#include "SiavNode.h"
#include "SiavModulation.h"
#include "SiavChannelBus.h"
#include "ofMain.h"
#include "ofxImGui.h"
#include "imgui.h"
#include "ofxOpenCv.h"

// ============================================================
//  BodyTrackerNode — posición horizontal del usuario con la cámara
//  Sustracción de fondo -> umbral -> morfología -> contorno más grande
//  Salida por el cable: la imagen (limpia) + posX como número
//  Canales en el bus:   tracker<id>/posX, posY, confianza, presente
// ============================================================

class BodyTrackerNode : public SiavNode, public SiavModulable {
public:
    // SIN ofPixels locales — usa SiavNode::inputPixels / outputPixels

    cv::Mat backgroundGray;
    bool hasBackground  = false;
    bool captureNextBg  = true;

    float diffThreshold = 35.0f;
    float minAreaRatio  = 0.015f;
    float smoothing     = 0.2f;
    bool  mirrorX       = true;
    bool  showMaskPreview = false;
    bool  showOverlay   = false;   // dibuja caja y centro (solo para depurar)
    float procScale     = 0.5f;    // procesar a menor resolución = más FPS

    // Decisión: presencia con histéresis (en cuadros)
    int framesParaEntrar = 5;      // cuadros seguidos con persona para decir "presente"
    int framesParaSalir  = 15;     // cuadros seguidos sin persona para decir "ausente"
    int cuentaCon = 0, cuentaSin = 0;
    bool presente = false;

    float posX       = 0.5f;
    float posY       = 0.5f;
    float confidence = 0.0f;

    BodyTrackerNode(int id, int inPin, int outPin)
        : SiavNode(id, "Body Tracker (CV)", NodeFamily::CHANEL, inPin, outPin) {
        // parametros que se pueden modular desde el Inspector
        addParam("Sensibilidad", &diffThreshold, 10.0f, 120.0f);
        addParam("Suavizado", &smoothing, 0.05f, 1.0f);
    }

    ~BodyTrackerNode() {
        SiavChannelBus::get().removePrefix(prefijo());
    }

    std::string prefijo() const { return "tracker" + ofToString(id) + "/"; }

    void process() override {
        if (!inputPixels.isAllocated()) return;

        int w        = inputPixels.getWidth();
        int h        = inputPixels.getHeight();
        int channels = inputPixels.getNumChannels();
        if (channels != 3 && channels != 4) return;

        int step = w * inputPixels.getBytesPerPixel();
        cv::Mat srcMat(h, w, (channels == 4) ? CV_8UC4 : CV_8UC3, inputPixels.getData(), step);

        // 1) gris a menor resolución (más rápido y menos ruido)
        cv::Mat gray, small;
        cv::cvtColor(srcMat, gray, (channels == 4) ? cv::COLOR_RGBA2GRAY : cv::COLOR_RGB2GRAY);
        float s = ofClamp(procScale, 0.25f, 1.0f);
        if (s < 0.99f) cv::resize(gray, small, cv::Size(), s, s, cv::INTER_AREA);
        else           small = gray;
        cv::GaussianBlur(small, small, cv::Size(9, 9), 0);

        // 2) fondo
        if (captureNextBg || !hasBackground || backgroundGray.size() != small.size()) {
            backgroundGray = small.clone();
            hasBackground  = true;
            captureNextBg  = false;
            presente = false; cuentaCon = 0; cuentaSin = 0;
        }

        // 3) diferencia + umbral + morfología (quita puntitos y rellena huecos)
        cv::Mat diff, thresh;
        cv::absdiff(backgroundGray, small, diff);
        cv::threshold(diff, thresh, diffThreshold, 255, cv::THRESH_BINARY);
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(7, 7));
        cv::morphologyEx(thresh, thresh, cv::MORPH_OPEN,  kernel);
        cv::morphologyEx(thresh, thresh, cv::MORPH_CLOSE, kernel);

        // 4) contorno más grande que pase el área mínima
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(thresh.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        int sw = thresh.cols, sh = thresh.rows;
        double maxArea = 0.0, minPixelArea = (double)(sw * sh) * minAreaRatio;
        int bestIdx = -1;
        for (size_t i = 0; i < contours.size(); i++) {
            double area = cv::contourArea(contours[i]);
            if (area > minPixelArea && area > maxArea) { maxArea = area; bestIdx = (int)i; }
        }

        // 5) decisión de presencia con histéresis
        bool detectado = false;
        cv::Rect bbox;
        int cx = 0, cy = 0;
        if (bestIdx >= 0) {
            cv::Moments m = cv::moments(contours[bestIdx]);
            if (m.m00 > 0.0) {
                detectado = true;
                float rawX = (float)(m.m10 / m.m00) / (float)sw;
                float rawY = (float)(m.m01 / m.m00) / (float)sh;
                if (mirrorX) rawX = 1.0f - rawX;
                rawX = ofClamp(rawX, 0.0f, 1.0f);
                rawY = ofClamp(rawY, 0.0f, 1.0f);
                // solo movemos posX cuando ya estamos seguros de que hay alguien
                if (presente) {
                    posX = posX + smoothing * (rawX - posX);
                    posY = posY + smoothing * (rawY - posY);
                }
                confidence = ofClamp((float)(maxArea / (sw * sh * 0.25)), 0.1f, 1.0f);
                bbox = cv::boundingRect(contours[bestIdx]);
                cx = (int)(m.m10 / m.m00);
                cy = (int)(m.m01 / m.m00);
            }
        }
        if (detectado) { cuentaCon++; cuentaSin = 0; }
        else           { cuentaSin++; cuentaCon = 0; confidence *= 0.85f; }
        if (!presente && cuentaCon >= framesParaEntrar) presente = true;
        if ( presente && cuentaSin >= framesParaSalir)  presente = false;

        outputNumericData = posX;

        // 6) imagen de salida: limpia por defecto (para no ensuciar el visual)
        if (showMaskPreview) {
            cv::Mat big, rgb;
            cv::resize(thresh, big, cv::Size(w, h), 0, 0, cv::INTER_NEAREST);
            cv::cvtColor(big, rgb, cv::COLOR_GRAY2RGB);
            outputPixels.allocate(w, h, OF_IMAGE_COLOR);
            memcpy(outputPixels.getData(), rgb.data, (size_t)w * h * 3);
        } else if (showOverlay && detectado) {
            cv::Mat vis;
            if (channels == 4) cv::cvtColor(srcMat, vis, cv::COLOR_RGBA2RGB);
            else               vis = srcMat.clone();
            float k = 1.0f / s;   // de la imagen chica a la grande
            cv::Rect r((int)(bbox.x * k), (int)(bbox.y * k), (int)(bbox.width * k), (int)(bbox.height * k));
            cv::rectangle(vis, r, presente ? cv::Scalar(50, 230, 100) : cv::Scalar(230, 200, 50), 2);
            cv::circle(vis, cv::Point((int)(cx * k), (int)(cy * k)), 8, cv::Scalar(255, 80, 80), -1);
            outputPixels.allocate(w, h, OF_IMAGE_COLOR);
            memcpy(outputPixels.getData(), vis.data, (size_t)w * h * 3);
        }
        // si no, el pass-through deja la imagen original intacta

        // 7) publicar en el bus
        auto& bus = SiavChannelBus::get();
        std::string p = prefijo();
        bus.set(p + "posX", posX);
        bus.set(p + "posY", posY);
        bus.set(p + "confianza", confidence);
        bus.set(p + "presente", presente ? 1.0f : 0.0f);
    }

    void drawUI() override {
        ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.45f, 1.0f), "Tracking Espacial (OpenCV)");
        ImGui::Spacing();

        if (ImGui::Button("Capturar Fondo Limpio", ImVec2(-1, 30)))
            captureNextBg = true;
        ImGui::TextDisabled("Sal del cuadro antes de capturar el fondo.");

        ImGui::SliderFloat("Sensibilidad", &diffThreshold, 10.0f, 120.0f, "%.1f");
        ImGui::SliderFloat("Area minima", &minAreaRatio, 0.002f, 0.1f, "%.3f");
        ImGui::SliderFloat("Suavizado", &smoothing, 0.05f, 1.0f, "%.2f");
        ImGui::SliderFloat("Escala proceso", &procScale, 0.25f, 1.0f, "%.2f");
        ImGui::Checkbox("Modo Espejo (X)", &mirrorX);
        ImGui::Checkbox("Ver caja (depurar)", &showOverlay);
        ImGui::SameLine();
        ImGui::Checkbox("Ver mascara", &showMaskPreview);

        ImGui::Separator();
        ImGui::SliderInt("Cuadros para entrar", &framesParaEntrar, 1, 30);
        ImGui::SliderInt("Cuadros para salir", &framesParaSalir, 1, 60);
        if (presente) ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.3f, 1.0f), "Estado: PRESENTE");
        else          ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f), "Estado: sin persona");

        ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.2f, 1.0f),
            "posX: %.3f | Confianza: %.2f", posX, confidence);
        ImGui::ProgressBar(posX, ImVec2(-1, 14), "");
        ImGui::TextDisabled("Canales en el bus: %s...", prefijo().c_str());
    }
};
