#pragma once
#include "SiavNode.h"
#include "SiavModulation.h"
#include "ofMain.h"
#include "ofxImGui.h"
#include "imgui.h"
#include <vector>

class DitheringNode : public SiavNode, public SiavModulable {
public:
    // SIN ofPixels locales

    int   colorLevels = 4;
    float brillo      = 0.0f;   // se suma a cada pixel antes de cuantizar (-128..128)
    int   pixelSize   = 1;      // 1 = resolucion completa, 4 = pixeles de 4x4

    DitheringNode(int id, int inPin, int outPin)
        : SiavNode(id, "Dithering", NodeFamily::TEXTURE, inPin, outPin) {
        // parametros que se pueden modular desde el Inspector
        addParam("Niveles", &colorLevels, 2, 16);
        addParam("Brillo", &brillo, -128.0f, 128.0f);
        addParam("Tamano de pixel", &pixelSize, 1, 8);
    }

    void process() override {
        if (!inputPixels.isAllocated()) return;

        int w        = inputPixels.getWidth();
        int h        = inputPixels.getHeight();
        int channels = inputPixels.getNumChannels();
        int ps       = std::max(1, pixelSize);
        int levels   = std::max(2, colorLevels);

        // trabajamos en una imagen mas chica si pixelSize > 1 (tambien es mas rapido)
        int sw = std::max(1, w / ps);
        int sh = std::max(1, h / ps);

        std::vector<float> buffer(sw * sh, 0.0f);
        const unsigned char* src = inputPixels.getData();

        for (int y = 0; y < sh; y++) {
            for (int x = 0; x < sw; x++) {
                int idx = ((y * ps) * w + (x * ps)) * channels;
                float r = src[idx];
                float g = (channels > 1) ? src[idx + 1] : r;
                float b = (channels > 2) ? src[idx + 2] : r;
                buffer[y * sw + x] = r * 0.299f + g * 0.587f + b * 0.114f + brillo;
            }
        }

        float factor = 255.0f / (levels - 1);

        for (int y = 0; y < sh; y++) {
            for (int x = 0; x < sw; x++) {
                int idx = y * sw + x;
                float old = ofClamp(buffer[idx], 0.0f, 255.0f);
                float nw  = round(old / 255.0f * (levels - 1)) * factor;
                buffer[idx] = nw;
                float err = old - nw;

                if (x + 1 < sw)              buffer[y*sw + x+1]     += err * 7.0f / 16.0f;
                if (x - 1 >= 0 && y+1 < sh)  buffer[(y+1)*sw + x-1] += err * 3.0f / 16.0f;
                if (y + 1 < sh)              buffer[(y+1)*sw + x]   += err * 5.0f / 16.0f;
                if (x + 1 < sw && y+1 < sh)  buffer[(y+1)*sw + x+1] += err * 1.0f / 16.0f;
            }
        }

        outputPixels.allocate(w, h, OF_IMAGE_COLOR);
        unsigned char* dst = outputPixels.getData();

        // regresamos a tamano completo (cada pixel chico se vuelve un bloque)
        for (int y = 0; y < h; y++) {
            int sy = std::min(y / ps, sh - 1);
            for (int x = 0; x < w; x++) {
                int sx = std::min(x / ps, sw - 1);
                unsigned char val = (unsigned char)ofClamp(buffer[sy * sw + sx], 0.0f, 255.0f);
                int di = (y * w + x) * 3;
                dst[di] = dst[di+1] = dst[di+2] = val;
            }
        }
    }

    void drawUI() override {
        ImGui::TextColored(ImVec4(0.6f, 0.45f, 0.85f, 1.0f), "Filtro: Floyd-Steinberg Dithering");
        ImGui::Spacing();
        ImGui::SliderInt("Niveles de Color", &colorLevels, 2, 16);
        ImGui::SliderFloat("Brillo", &brillo, -128.0f, 128.0f, "%.0f");
        ImGui::SliderInt("Tamano de pixel", &pixelSize, 1, 8);
    }
};
