#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace {

struct Task {
    std::string name;
    char mark;
    int core;
    int priority;
    int periodMs;
    int nextReleaseMs;
    int cpuMs;
    int remainingMs = 0;
    int cycle = 0;
};

void event(bool enabled, int ms, int core, const Task& task, const std::string& text)
{
    if (enabled) {
        std::cout << "t=" << ms << " ms | core " << core << " | " << task.name
                  << " | ciclo " << task.cycle << " | " << text << '\n';
    }
}

} // namespace

int main(int argc, char** argv)
{
    int durationMs = 1200;
    int controlCpuMs = 2;  // estimado; no está medido en el firmware
    int missionExtraMs = 1; // estimado, cada quinta vuelta de control
    int imuCpuMs = 1;      // estimado; incluye transacción I2C y copia a RobotState
    int tofCpuMs = 1;      // estimado por inicio/fin de lectura y actualización del estado
    int tofBudgetMs = 33;  // cfg::TOF_BUDGET_US
    int tofPollMs = 2;     // vTaskDelay(2 ms) al esperar resultado en vl53l0x_read_single
    int rosCpuMs = 2;      // estimado; publicar por WiFi depende de la red
    int tofGapMs = 5;      // vTaskDelay de tofTask
    int encoderPps = 20;   // modelo de velocidad de cada disco ITR9608
    int leftDir = 1;       // orden sintética al controlador: -1 atrás, 0 stop, +1 delante
    int rightDir = 1;
    int reverseAtMs = 500; // invierte ambas órdenes en este instante; negativo = no invertir
    bool verbose = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto readInt = [&](int& value) {
            if (i + 1 >= argc) return false;
            value = std::atoi(argv[++i]);
            return true;
        };
        if (arg == "--events") verbose = true;
        else if (arg == "--duration") { if (!readInt(durationMs)) return 2; }
        else if (arg == "--control-cpu") { if (!readInt(controlCpuMs)) return 2; }
        else if (arg == "--mission-extra") { if (!readInt(missionExtraMs)) return 2; }
        else if (arg == "--imu-cpu") { if (!readInt(imuCpuMs)) return 2; }
        else if (arg == "--tof-cpu") { if (!readInt(tofCpuMs)) return 2; }
        else if (arg == "--tof-budget") { if (!readInt(tofBudgetMs)) return 2; }
        else if (arg == "--tof-poll") { if (!readInt(tofPollMs)) return 2; }
        else if (arg == "--ros-cpu") { if (!readInt(rosCpuMs)) return 2; }
        else if (arg == "--tof-gap") { if (!readInt(tofGapMs)) return 2; }
        else if (arg == "--encoder-pps") { if (!readInt(encoderPps)) return 2; }
        else if (arg == "--left-dir") { if (!readInt(leftDir)) return 2; }
        else if (arg == "--right-dir") { if (!readInt(rightDir)) return 2; }
        else if (arg == "--reverse-at") { if (!readInt(reverseAtMs)) return 2; }
        else {
            std::cerr << "Argumento desconocido o valor ausente: " << arg << '\n';
            return 2;
        }
    }

    if (durationMs <= 0 || controlCpuMs <= 0 || missionExtraMs < 0 ||
        imuCpuMs <= 0 || tofCpuMs <= 0 || tofBudgetMs <= 0 || tofPollMs <= 0 ||
        rosCpuMs <= 0 || tofGapMs < 0 || encoderPps < 0 ||
        leftDir < -1 || leftDir > 1 || rightDir < -1 || rightDir > 1) {
        std::cerr << "Duracion y trabajos CPU deben ser > 0; extras/pausas no pueden ser negativos.\n";
        return 2;
    }

    std::vector<Task> tasks = {
        {"control", 'C', 1, 8, 10, 0, controlCpuMs},
        {"ToF",     'T', 1, 7,  0, 0, tofCpuMs},
        {"IMU",     'I', 1, 6, 10, 0, imuCpuMs},
        {"uROS",    'U', 0, 5, 20, 0, rosCpuMs},
    };

    std::cout << "Simulacion de la planificacion de scaler_firmware (modelo nativo, no ejecuta FreeRTOS)\n"
              << "Duracion=" << durationMs << " ms; control cada 10 ms; IMU cada 10 ms; "
              << "mision cada 5 ciclos de control; uROS cada 20 ms.\n"
              << "ToF: presupuesto " << tofBudgetMs << " ms/sensor + " << tofCpuMs
              << " ms CPU estimado para lanzamiento/sondeo/lectura; vTaskDelay de " << tofPollMs
              << " ms entre sondeos y pausa " << tofGapMs << " ms entre pares.\n"
              << "ITR9608: 20 huecos/vuelta, " << encoderPps << " pulsos/s; orden L=" << leftDir
              << " R=" << rightDir << ", invertir en t=" << reverseAtMs << " ms.\n"
              << "Leyenda: C=control, T=ToF, I=IMU, U=uROS, .=core ocioso (cada caracter=1 ms).\n"
              << "Los tiempos CPU son estimaciones editables, no medidas del ESP32.\n\n";

    // ToF: launch, wait/check start bit, wait/poll result, read result; repetir para der y pausar.
    // Se aproxima el primer bucle de 1 ms y el bucle de resultado con esperas de 2 ms.
    int tofStage = 0;
    int tofWakeMs = 0;
    int tofDeadlineMs = 0;
    Task* running[2] = {nullptr, nullptr};
    Task& tof = tasks[1];
    tof.cycle = 1;
    tof.remainingMs = tofCpuMs;
    int32_t slotL = 0, slotR = 0;
    int32_t signedPulsesL = 0, signedPulsesR = 0;
    int32_t pendingPulsesL = 0, pendingPulsesR = 0;
    int appliedDirL = leftDir, appliedDirR = rightDir;
    int encoderPhaseL = 0, encoderPhaseR = 0;
    std::string timeline[2];

    if (verbose) std::cout << "EVENTOS DE PLANIFICACION\n";

    for (int now = 0; now < durationMs; ++now) {
        const bool reversing = reverseAtMs >= 0 && now >= reverseAtMs;
        const int commandL = reversing ? -leftDir : leftDir;
        const int commandR = reversing ? -rightDir : rightDir;
        auto pulse = [&](int direction, int& phase, int32_t& pending, const char* side) {
            if (direction == 0) return;
            phase += encoderPps;
            if (phase < 1000) return;
            phase -= 1000;
            ++pending; // PCNT acumula el flanco; el control aplicara el signo al leerlo
            if (verbose) {
                std::cout << "t=" << now << " ms | PCNT " << side << " | flanco acumulado por hardware\n";
            }
        };
        pulse(commandL, encoderPhaseL, pendingPulsesL, "izq");
        pulse(commandR, encoderPhaseR, pendingPulsesR, "der");

        for (Task& task : tasks) {
            if (task.periodMs == 0 || now != task.nextReleaseMs) continue;
            if (task.remainingMs > 0) {
                event(verbose, now, task.core, task, "nuevo periodo con trabajo pendiente: deadline perdido");
                task.remainingMs = 0;
            }
            ++task.cycle;
            task.remainingMs = task.cpuMs;
            if (task.name == "control") {
                signedPulsesL += pendingPulsesL * appliedDirL;
                signedPulsesR += pendingPulsesR * appliedDirR;
                slotL = (slotL + pendingPulsesL * appliedDirL % 20 + 20) % 20;
                slotR = (slotR + pendingPulsesR * appliedDirR % 20 + 20) % 20;
                pendingPulsesL = pendingPulsesR = 0; // como Encoder::update(), consume el delta PCNT
                event(verbose, now, task.core, task, "incluye DriveTrain.update(): lee PCNT y aplica direccion de mando a angulos/slots");
                appliedDirL = commandL;
                appliedDirR = commandR;
            }
            if (task.name == "control" && task.cycle % 5 == 0) {
                task.remainingMs += missionExtraMs;
                event(verbose, now, task.core, task, "incluye mission.update() (cada 5 ciclos)");
            }
            if (task.name == "uROS") {
                const int publishTick = task.cycle - 1;
                std::string pubs = "publica IMU";
                if (publishTick % 4 == 0) pubs += ", joint_states";
                if (publishTick % 5 == 0) pubs += ", odom y rangos";
                if (publishTick % 25 == 0) pubs += ", estados mision/salto";
                event(verbose, now, task.core, task, pubs);
                if (task.cycle % 100 == 0) event(verbose, now, task.core, task, "ping al agente");
                if (task.cycle % 3000 == 0) event(verbose, now, task.core, task, "sincronizacion de hora");
            }
            task.nextReleaseMs += task.periodMs;
        }

        if ((tofStage == 1 || tofStage == 7) && now >= tofWakeMs) {
            const bool rightSensor = tofStage == 7;
            tofStage = rightSensor ? 8 : 2;
            tof.remainingMs = tofCpuMs;
            event(verbose, now, 1, tof, rightSensor ? "comprueba bit de inicio der" : "comprueba bit de inicio izq");
        } else if ((tofStage == 3 || tofStage == 9) && now >= tofWakeMs) {
            tofStage = (tofStage == 3) ? 4 : 10;
            tof.remainingMs = tofCpuMs;
            event(verbose, now, 1, tof, (tofStage == 4) ? "sondeo resultado izq" : "sondeo resultado der");
        } else if (tofStage == 12 && now >= tofWakeMs) {
            ++tof.cycle;
            tofStage = 0;
            tof.remainingMs = tofCpuMs;
        }

        for (int core = 0; core < 2; ++core) {
            Task* selected = nullptr;
            for (Task& task : tasks) {
                if (task.core == core && task.remainingMs > 0 &&
                    (selected == nullptr || task.priority > selected->priority)) {
                    selected = &task;
                }
            }

            if (selected == nullptr) {
                timeline[core] += '.';
                continue;
            }
            timeline[core] += selected->mark;

            if (selected != running[core]) {
                if (running[core] != nullptr) {
                    event(verbose, now, core, *running[core], "preemptada por " + selected->name);
                }
                std::string label = "despacho; CPU pendiente=" + std::to_string(selected->remainingMs) + " ms";
                if (selected == &tof) {
                    const bool left = tofStage <= 5;
                    label += left ? "; sensor izq" : "; sensor der";
                }
                event(verbose, now, core, *selected, label);
                running[core] = selected;
            }

            --selected->remainingMs;
            if (selected->remainingMs == 0) {
                event(verbose, now + 1, core, *selected, "fin de trabajo CPU");
                if (selected == &tof) {
                    if (tofStage == 0) {
                        tofStage = 1;
                        tofDeadlineMs = now + 1 + tofBudgetMs;
                        tofWakeMs = now + 1 + 1; // vTaskDelay(1 ms): comprobar que arrancó
                        event(verbose, now + 1, core, tof, "inicia conversion izq; comprueba bit de inicio");
                    } else if (tofStage == 2) {
                        tofStage = 3;
                        tofWakeMs = now + 1 + tofPollMs;
                    } else if (tofStage == 4) {
                        if (now + 1 >= tofDeadlineMs) {
                            tofStage = 5;
                            tof.remainingMs = tofCpuMs;
                            event(verbose, now + 1, core, tof, "lectura del resultado izq");
                        } else {
                            tofStage = 3;
                            tofWakeMs = now + 1 + tofPollMs;
                        }
                    } else if (tofStage == 5) {
                        tofStage = 6;
                        tof.remainingMs = tofCpuMs;
                    } else if (tofStage == 6) {
                        tofStage = 7;
                        tofDeadlineMs = now + 1 + tofBudgetMs;
                        tofWakeMs = now + 1 + 1;
                        event(verbose, now + 1, core, tof, "inicia conversion der; comprueba bit de inicio");
                    } else if (tofStage == 8) {
                        tofStage = 9;
                        tofWakeMs = now + 1 + tofPollMs;
                    } else if (tofStage == 10) {
                        if (now + 1 >= tofDeadlineMs) {
                            tofStage = 11;
                            tof.remainingMs = tofCpuMs;
                            event(verbose, now + 1, core, tof, "lectura del resultado der");
                        } else {
                            tofStage = 9;
                            tofWakeMs = now + 1 + tofPollMs;
                        }
                    } else if (tofStage == 11) {
                        tofStage = 12;
                        tofWakeMs = now + 1 + tofGapMs;
                        event(verbose, now + 1, core, tof, "par de rangos actualizado; espera entre pares");
                    }
                }
                running[core] = nullptr;
            }
        }
    }

    std::cout << "\nENCODERS ITR9608 (modulo 20): izquierda slot=" << slotL
              << ", pulsos firmados=" << signedPulsesL << "; derecha slot=" << slotR
              << ", pulsos firmados=" << signedPulsesR << ".\n";
    std::cout << "LINEA TEMPORAL (cada caracter representa 1 ms)\n";
    for (int start = 0; start < durationMs; start += 100) {
        const int end = std::min(start + 100, durationMs);
        std::cout << "\nt=" << start << ".." << end - 1 << " ms\n";
        std::cout << "core 0 | " << timeline[0].substr(start, end - start) << '\n';
        std::cout << "core 1 | " << timeline[1].substr(start, end - start) << '\n';
    }

    std::cout << "\nToF sigue vTaskDelay durante el presupuesto, no ocupa CPU todo ese tiempo. "
                 "La tarea uROS se supone conectada y el coste de CPU de sus publicaciones es estimado.\n";
    return 0;
}
