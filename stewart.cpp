// Платформа Стюарта. Расчёт из учебника "СТЕМ Мастерская ч.2", гл. 4, перенесён на NanoPi.
// wiki.appliedrobotics.ru/metod/STEM_master_pt2/g_4.html   На железе ЕЩЁ НЕ ПРОВЕРЕНО.
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <csignal>
#include <ctime>
#include <algorithm>
#include <unistd.h>
#include "dynamixel_sdk.h"

const float s = 211, a = 35, b = 100, p = 110;
const float FI_B[6] = {0.61, 1.48, 2.7, 3.58, 4.8, 5.6};
const float FI_P[6] = {0.13, 1.95, 2.22, 4.04, 4.31, 6.13};

dynamixel::PortHandler *port;
dynamixel::PacketHandler *ph;
volatile sig_atomic_t stopFlag = 0;
int speed = 5;   // шагов за 0,1 с, меняется командой v (1..10)
void onSignal(int) { stopFlag = 1; }
int32_t velLimit[6], accLimit[6];   // ограничения скорости и ускорения вне demo

// Каждый обмен повторяется до 5 раз: единичный сбой связи не страшен
bool report(int id, int addr, int r, uint8_t e) {
    printf("ID %d, регистр %d: %s (код привода %d)\n", id, addr, ph->getTxRxResult(r), e);
    return false;
}
bool wr(int id, int addr, int len, int32_t v) {
    uint8_t e = 0; int r = 0;
    for (int n = 0; n < 5; n++) {
        r = len == 1 ? ph->write1ByteTxRx(port, id, addr, v, &e)
                     : ph->write4ByteTxRx(port, id, addr, v, &e);
        if (r == COMM_SUCCESS && e == 0) return true;
        usleep(20000);
    }
    return report(id, addr, r, e);
}
bool rd(int id, int32_t &v, int addr = 132) {
    uint8_t e = 0; uint32_t raw = 0; int r = 0;
    for (int n = 0; n < 5; n++) {
        r = ph->read4ByteTxRx(port, id, addr, &raw, &e);
        if (r == COMM_SUCCESS && e == 0) { v = (int32_t)raw; return true; }
        usleep(20000);
    }
    return report(id, addr, r, e);
}

// Средние положения приводов задаются командой zero и хранятся в zero.txt.
// Направление: ID 1,3,5 вверх - позиция растёт, ID 2,4,6 - убывает.
int mid[6];
bool haveZero = false;

// Как собраны рычаги в паре: 1 - концами друг от друга, 2 - друг к другу.
// Привод это сообщить не может, поэтому спрашивается в zero и лежит в zero.txt.
// beta - направление рычага от вала к шарниру тяги (от оси X против часовой), рад
float beta[6];
void setArms(int type) {
    const float deg[2][6] = {{330, 150, 90, 270, 210, 30}, {150, 330, 270, 90, 30, 210}};
    for (int i = 0; i < 6; i++) beta[i] = deg[type - 1][i] * M_PI / 180;
}
int real(int i, int book) { return mid[i] - (book - 2048); }

bool loadZero() {
    FILE *f = fopen("zero.txt", "r");
    if (!f) return false;
    bool good = true;
    for (int i = 0; i < 6; i++)
        good = fscanf(f, "%d", &mid[i]) == 1 && mid[i] > 500 && mid[i] < 3600 && good;
    int type = 0;
    good = fscanf(f, "%d", &type) == 1 && (type == 1 || type == 2) && good;
    if (good) setArms(type);
    fclose(f);
    return good;
}

// Обратная задача. Матрица поворота из учебника, формулы угла исправлены:
// M берётся по вертикали C, N учитывает позу и направление рычага.
// Результат в шагах привода
bool solve(float x, float y, float z, float al, float be, float ga, int *goal) {
    // Крайние высоты при ровной платформе: все рычаги строго вертикально
    if (x == 0 && y == 0 && al == 0 && be == 0 && ga == 0 && (z >= 240 || z <= 170)) {
        for (int i = 0; i < 6; i++) {
            int up = z >= 240 ? 1024 : -1024;          // 1024 шага = 90 градусов
            goal[i] = real(i, 2048 + ((i % 2) ? up : -up));
        }
        return true;
    }
    for (int i = 0; i < 6; i++) {
        float bx = b * cos(FI_B[i]), by = b * sin(FI_B[i]);
        float px = p * cos(FI_P[i]), py = p * sin(FI_P[i]);
        float A = cos(al)*cos(be)*px + (-sin(al)*cos(ga) + cos(al)*sin(be)*sin(ga))*py - bx + x;
        float B = sin(al)*cos(be)*px + (cos(al)*cos(ga) + sin(al)*sin(be)*sin(ga))*py - by + y;
        float C = -sin(be)*px + cos(be)*sin(ga)*py + z;
        float l = sqrt(A*A + B*B + C*C);
        float L = l*l - s*s + a*a;
        float M = 2*a*C;
        float N = 2*a*(cos(beta[i])*A + sin(beta[i])*B);
        float k = L / sqrt(M*M + N*N);
        if (fabs(k) > 1) return false;
        float ang = asin(k) - atan2(N, M);     // плюс - рычаг вверх
        if (!(i % 2)) ang = -ang;              // перевод в знак для real()
        if (fabs(ang) > 1.571) return false;   // не дальше 90 градусов
        goal[i] = real(i, 2048 + lround(ang * 2048 / M_PI));
    }
    return true;
}

// Все шесть приводов идут к цели одновременно, маленькими шагами
bool moveTo(const int *goal) {
    int32_t from[6];
    int longest = 0;
    for (int i = 0; i < 6; i++) {
        if (!rd(i + 1, from[i]) || from[i] < 0 || from[i] > 4095) return false;
        longest = std::max(longest, std::abs(goal[i] - (int)from[i]));
    }
    for (int i = 0; i < 6; i++)
        if (!wr(i + 1, 116, 4, from[i]) || !wr(i + 1, 64, 1, 1)) return false;
    int steps = longest / speed + 1;
    printf("Движение, примерно %d с...\n", steps / 8 + 1);
    fflush(stdout);
    for (int n = 1; n <= steps && !stopFlag; n++) {
        for (int i = 0; i < 6; i++)
            if (!wr(i + 1, 116, 4, from[i] + (goal[i] - from[i]) * n / steps)) return false;
        usleep(100000);
        for (int i = 0; i < 6; i++) {          // привод отстаёт: что-то мешает
            int32_t now;
            if (!rd(i + 1, now) || std::abs(now - (from[i] + (goal[i] - from[i]) * n / steps)) > 60) {
                for (int j = 0; j < 6; j++) { int32_t q; if (rd(j + 1, q)) wr(j + 1, 116, 4, q); }
                printf("ID %d отстаёт или не отвечает\n", i + 1);
                return false;
            }
        }
    }
    if (!stopFlag) {                           // дождаться остановки и показать итог
        usleep(700000);
        for (int i = 0; i < 6; i++) {
            int32_t now;
            if (!rd(i + 1, now)) return false;
            printf("ID %d: пришёл в %d (цель %d)\n", i + 1, now, goal[i]);
        }
        puts("Готово");
    }
    return true;
}

// Все рычаги в горизонталь одним плавным движением
bool home() {
    int goal[6];
    for (int i = 0; i < 6; i++) goal[i] = real(i, 2048);
    return moveTo(goal);
}

// Выключить момент, дать выставить платформу руками и запомнить положение
bool zero() {
    char ans[16];
    puts("Придержите платформу! Сейчас момент выключится.");
    for (int i = 0; i < 6; i++) if (!wr(i + 1, 64, 1, 0)) return false;
    puts("Выставьте руками СРЕДНЕЕ положение (ровно) и нажмите Enter, q - отмена");
    if (!fgets(ans, sizeof(ans), stdin) || ans[0] == 'q') return true;
    int32_t now[6];
    for (int i = 0; i < 6; i++)
        if (!rd(i + 1, now[i]) || now[i] <= 500 || now[i] >= 3600) return false;
    int type = 0;
    while (type != 1 && type != 2) {
        puts("Посмотрите сверху: рычаги в паре концами 1 - друг от друга, 2 - друг к другу (q - отмена)");
        if (!fgets(ans, sizeof(ans), stdin) || ans[0] == 'q') return true;
        type = atoi(ans);
    }
    FILE *f = fopen("zero.txt", "w");
    if (!f) return false;
    for (int i = 0; i < 6; i++) { mid[i] = now[i]; fprintf(f, "%d\n", mid[i]); printf("ID %d: %d\n", i + 1, mid[i]); }
    fprintf(f, "%d\n", type);
    fclose(f);
    setArms(type);
    haveZero = true;
    puts("Среднее положение сохранено");
    return true;
}

void restoreLimits() {
    for (int i = 0; i < 6; i++) {
        wr(i + 1, 112, 4, velLimit[i]);
        wr(i + 1, 108, 4, accLimit[i]);
    }
}

// Зрелищный режим: узоры по рычагам напрямую (без расчёта позы), deg - размах
bool demoRun(int deg) {
    int goal[6];
    for (int i = 0; i < 6; i++) goal[i] = real(i, 2048);
    if (!moveTo(goal)) return false;
    for (int i = 0; i < 6; i++)
        if (!wr(i + 1, 112, 4, 30) || !wr(i + 1, 108, 4, 20)) return false;
    const float A = deg * 2048 / 180.0;
    const char *name[3] = {"Волна по кругу", "Скручивание", "Вверх-вниз"};
    for (int act = 0; act < 3 && !stopFlag; act++) {
        puts(name[act]);
        timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        for (float sec = 0; sec < 16 && !stopFlag; ) {
            float env = std::max(0.0f, std::min(1.0f, std::min(sec, 16 - sec) / 2));
            float w = 2 * M_PI * sec / 8;              // 8 секунд на цикл
            for (int i = 0; i < 6; i++) {
                int sign = (i % 2) ? 1 : -1;           // соседние рычаги зеркальны
                float v = act == 0 ? sign * cos(w - FI_P[i])
                        : act == 1 ? sin(w)
                        : sign * sin(w);
                goal[i] = real(i, 2048 + lround(A * env * v));
                if (!wr(i + 1, 116, 4, goal[i])) return false;
            }
            usleep(50000);
            for (int i = 0; i < 6; i++) {
                int32_t now;
                if (!rd(i + 1, now)) return false;
                if (std::abs((int)now - goal[i]) > 120) {
                    for (int j = 0; j < 6; j++) { int32_t q; if (rd(j + 1, q)) wr(j + 1, 116, 4, q); }
                    printf("ID %d отстаёт, стоп\n", i + 1);
                    return false;
                }
            }
            clock_gettime(CLOCK_MONOTONIC, &t1);
            sec = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) / 1e9;
        }
    }
    restoreLimits();
    if (stopFlag) return true;
    for (int i = 0; i < 6; i++) goal[i] = real(i, 2048);
    return moveTo(goal);
}

bool demo(int deg) {
    bool ok = demoRun(deg);
    restoreLimits();
    return ok;
}

int main() {
    port = dynamixel::PortHandler::getPortHandler("/dev/ttyS2");
    ph = dynamixel::PacketHandler::getPacketHandler(2.0);
    if (!port->openPort() || !port->setBaudRate(1000000)) { puts("Порт не открылся"); return 1; }
    for (int id = 1; id <= 6; id++) {
        uint8_t mode = 0, drive = 0, e = 0;
        if (ph->read1ByteTxRx(port, id, 11, &mode, &e) != COMM_SUCCESS || mode != 3 ||
            ph->read1ByteTxRx(port, id, 10, &drive, &e) != COMM_SUCCESS) {
            printf("ID %d: нет ответа или не тот режим\n", id); return 1;
        }
        velLimit[id - 1] = (drive & 4) ? 200 : 10;   // ограничение скорости
        wr(id, 112, 4, velLimit[id - 1]);
        if (!rd(id, accLimit[id - 1], 108)) return 1;
    }
    struct sigaction sa{};
    sa.sa_handler = onSignal;
    sigaction(SIGINT, &sa, nullptr);

    char line[128];
    haveZero = loadZero();
    if (!haveZero) puts("Сначала задайте среднее положение: введите zero");
    while (!stopFlag) {
        printf("\nВведите X Y Z Alfa Beta Gamma (пример: 0 0 200 0 0 0): ");
        if (!fgets(line, sizeof(line), stdin) || line[0] == 'q') break;
        if (line[0] == 'z') {
            if (!zero()) { puts("Не удалось сохранить положение"); break; }
            continue;
        }
        if (!haveZero && line[0] != 'v') { puts("Сначала введите zero"); continue; }
        if (line[0] == 'd') {
            int deg = 15;
            sscanf(line, "demo %d", &deg);
            deg = std::max(5, std::min(25, deg));
            if (!demo(deg)) { puts("ОШИБКА. Отключите питание и проверьте."); break; }
            continue;
        }
        if (line[0] == 'v') {
            int v;
            if (sscanf(line + 1, "%d", &v) == 1) speed = std::max(1, std::min(10, v));
            printf("Скорость %d из 10\n", speed);
            continue;
        }
        if (line[0] == 'h') {
            if (!home()) { puts("ОШИБКА привода. Отключите питание и проверьте."); break; }
            continue;
        }
        float x, y, z, al, be, ga;
        if (sscanf(line, "%f %f %f %f %f %f", &x, &y, &z, &al, &be, &ga) != 6) { puts("Нужно 6 чисел"); continue; }
        if (fabs(x) > 10 || fabs(y) > 10 || z < 170 || z > 240 ||
            fabs(al) > 5 || fabs(be) > 5 || fabs(ga) > 5) {
            puts("Пределы: X,Y ±10; Z 170..240; углы ±5"); continue;
        }
        int goal[6];
        float d = M_PI / 180;
        if (!solve(x, y, z, al*d, be*d, ga*d, goal)) { puts("Положение недостижимо"); continue; }
        bool readOk = true;
        for (int i = 0; i < 6; i++) {
            int32_t now = 0;
            readOk = rd(i + 1, now) && readOk;
            printf("ID %d: сейчас %d -> будет %d\n", i + 1, now, goal[i]);
        }
        if (!readOk) { puts("Ошибка чтения, движение отменено"); continue; }
        if (!moveTo(goal)) { puts("ОШИБКА привода. Отключите питание и проверьте."); break; }
    }
    puts("\nПридержите платформу и нажмите Enter");
    clearerr(stdin);
    getchar();
    for (int id = 1; id <= 6; id++) wr(id, 64, 1, 0);
    port->closePort();
    return 0;
}
