#pragma once
#include "ofMain.h"
#include <map>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

// ============================================================
//  SiavChannelBus.h  —  Canales con nombre (estilo CHOP de TD)
//
//  Como cada cable de SIAV solo lleva un número, aquí cualquier
//  nodo puede publicar varios valores con nombre, por ejemplo
//  "serial/d_filtrada". El Signal Monitor los lee y los muestra.
//  Es un módulo aparte: no cambia SiavNode ni NodeCanvas.
// ============================================================

struct SiavChannel {
    float value = 0.0f;
    uint64_t lastRx = 0;            // ms en que llegó el último dato real
    std::deque<uint64_t> rxTimes;   // llegadas del último segundo (para los Hz)
    float hz = 0.0f;
};

class SiavChannelBus {
public:
    static SiavChannelBus& get() {
        static SiavChannelBus bus;
        return bus;
    }

    // stampMs = momento en que llegó el dato (0 = ahora).
    // Si el stamp no cambia, el valor se actualiza pero no cuenta como dato nuevo.
    void set(const std::string& name, float v, uint64_t stampMs = 0) {
        std::lock_guard<std::mutex> lock(mtx);
        uint64_t now = ofGetElapsedTimeMillis();
        if (stampMs == 0) stampMs = now;

        SiavChannel& ch = channels[name];
        ch.value = v;
        if (stampMs != ch.lastRx) {
            ch.lastRx = stampMs;
            ch.rxTimes.push_back(stampMs);
        }
        while (!ch.rxTimes.empty() && now - ch.rxTimes.front() > 1000)
            ch.rxTimes.pop_front();
        ch.hz = (float)ch.rxTimes.size();
    }

    // Copia de todos los canales (para leer sin pelear con otros hilos)
    std::map<std::string, SiavChannel> snapshot() {
        std::lock_guard<std::mutex> lock(mtx);
        return channels;
    }

    // Lee un solo canal. Regresa false si no existe.
    bool getValue(const std::string& name, float& out) {
        std::lock_guard<std::mutex> lock(mtx);
        auto it = channels.find(name);
        if (it == channels.end()) return false;
        out = it->second.value;
        return true;
    }

    // Lista de nombres (para los menús de la modulación)
    std::vector<std::string> names() {
        std::lock_guard<std::mutex> lock(mtx);
        std::vector<std::string> v;
        for (auto& kv : channels) v.push_back(kv.first);
        return v;
    }

    // Borra los canales que empiezan con un prefijo (ej. al borrar un nodo)
    void removePrefix(const std::string& prefix) {
        std::lock_guard<std::mutex> lock(mtx);
        for (auto it = channels.begin(); it != channels.end(); ) {
            if (it->first.rfind(prefix, 0) == 0) it = channels.erase(it);
            else ++it;
        }
    }

private:
    std::map<std::string, SiavChannel> channels;
    std::mutex mtx;
};
