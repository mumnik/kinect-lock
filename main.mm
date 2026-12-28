// Блокирует Mac, когда человек отошёл от стола. Kinect v1, только глубина, ничего не записывается.
#import <Cocoa/Cocoa.h>
#import <IOKit/pwr_mgt/IOPMLib.h>
#import <ServiceManagement/ServiceManagement.h>
#include <CoreAudio/CoreAudio.h>
#import "visual.h"
#include <CommonCrypto/CommonCrypto.h>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <libfreenect.h>
#include <dlfcn.h>
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>
#include <string>
#include <random>
#include <cmath>
#include <algorithm>

static const int W = 640, H = 480, B = 16, GW = W / B, GH = H / B, GN = GW * GH;
static double now() { return NSProcessInfo.processInfo.systemUptime; }

// ---------- Логика: чистая, без железа и часов ----------
struct Presence {
    enum Act { None, Warn, Cancel, Lock, Wake };
    double delay = 60, stillExtra = 60, warnFor = 5, learnFrom = 0;
    // снимок = среднее по сетке 40x30 за ~0,2 с
    std::vector<float> sum = std::vector<float>(GN), hist[4], model = std::vector<float>(GN), active = std::vector<float>(GN);
    std::vector<int> cnt = std::vector<int>(GN);
    int frames = 0, nh = 0, moving = 0, runs = 0, tot = 0;
    float similar = 1; bool known = false;
    double lastAlive = -1, quietSince = -1, warnAt = -1;
    bool warned = false, woke = false;

    // Шум Kinect растёт как квадрат расстояния: 6 мм на 0,8 м, 10 на 1 м, 22 на 1,5 м.
    static float limit(float mm) { return 10 * mm * mm / 1e6f; }
    // Самое большое связное пятно: шум даёт россыпь, человек цельную область.
    static int largest(std::vector<char> &m) {
        int best = 0; std::vector<int> st;
        for (int i = 0; i < GN; i++) if (m[i]) {
            int n = 0; st.assign(1, i); m[i] = 0;
            while (!st.empty()) { int k = st.back(), x = k % GW, y = k / GW; st.pop_back(); n++;
                auto go = [&](int q) { if (m[q]) { m[q] = 0; st.push_back(q); } };
                if (x) go(k - 1); if (x < GW - 1) go(k + 1); if (y) go(k - GW); if (y < GH - 1) go(k + GW); }
            best = std::max(best, n);
        }
        return best;
    }
    void reset(double t) { nh = frames = runs = 0; std::fill(sum.begin(), sum.end(), 0); std::fill(cnt.begin(), cnt.end(), 0); alive(t); learnFrom = t + 3; }
    void alive(double t) { lastAlive = t; }

    void frame(const uint16_t *d) {
        for (int y = 0; y < H; y += 2) for (int x = 0; x < W; x += 2) {
            int v = d[y * W + x];
            if (v > 450 && v < 1500) { int b = (y / B) * GW + x / B; sum[b] += v; cnt[b]++; }
        }
        frames++;
    }
    // Вызывается ~5 раз в секунду. idle: секунд без клавиатуры и мыши.
    Act tick(double t, double idle, bool locked) {
        if (lastAlive < 0) { lastAlive = t; learnFrom = t + 3; }   // первые секунды сенсор «скачет»
        if (!frames) return None;
        std::vector<float> g(GN);
        int need = frames * (B / 2) * (B / 2) * 7 / 10;   // блок считается, если заполнен на 70%
        for (int i = 0; i < GN; i++) g[i] = cnt[i] >= need ? sum[i] / cnt[i] : 0;
        std::fill(sum.begin(), sum.end(), 0); std::fill(cnt.begin(), cnt.end(), 0); frames = 0;
        moving = 0;
        bool learn = !locked && t > learnFrom;
        if (learn) for (auto &a : active) a *= .9995f;   // старое забывается примерно за 5 минут
        if (nh >= 4) {
            auto &old = hist[nh % 4];   // ~0,8 с назад
            std::vector<char> m(GN);
            for (int i = 0; i < GN; i++) if (g[i] > 0 && old[i] > 0 && std::abs(g[i] - old[i]) > limit(g[i])) {
                m[i] = 1;
                if (learn) active[i] += 1;
            }
            moving = largest(m);
        }
        hist[nh++ % 4] = g;
        runs = moving >= 5 ? runs + 1 : 0;
        bool motion = runs >= 2;

        if (locked) {
            alive(t); warned = false;
            if (!motion) { if (quietSince < 0) quietSince = t; if (t - quietSince > 4) woke = false; return None; }
            bool back = !woke; quietSince = -1; woke = true;
            return back ? Wake : None;
        }
        quietSince = -1; woke = true;   // сразу после блокировки экран сам не будим
        if (learn && idle < 3) for (int i = 0; i < GN; i++) if (g[i] > 0) model[i] = model[i] > 0 ? model[i] * .97f + g[i] * .03f : g[i];
        // Похоже ли место на «человек сидит»: только блоки, где раньше бывало движение.
        // Вес блока = как часто там двигались: руки, голова и плечи важнее стены.
        float all = 0, eq = 0; tot = 0;
        for (int i = 0; i < GN; i++) if (active[i] >= 3 && model[i] > 0) {
            tot++; all += active[i]; if (g[i] > 0 && std::abs(g[i] - model[i]) < 90) eq += active[i];
        }
        known = tot >= 15; similar = known ? eq / all : 1;

        if (motion || idle < 1.5) alive(t);
        if (idle < t - lastAlive) alive(t - idle);
        double limit = known && similar < .6f ? delay : delay + stillExtra;
        double quiet = t - lastAlive;
        if (quiet < limit - warnFor) { if (warned) { warned = false; return Cancel; } return None; }
        if (!warned) { warned = true; warnAt = t; return Warn; }
        if (t - warnAt >= warnFor) { warned = false; alive(t); return Lock; }
        return None;
    }
};

// ---------- Взмах рукой: чистая логика, 30 кадров/с ----------
struct Swipe {
    static const int S = 4, SW = W / S, SH = H / S, SN = SW * SH;
    struct Pt { double t; float x, y, z, area, ahead, w, h; };
    std::vector<float> ref = std::vector<float>(SN);   // как место выглядело последние секунды
    std::vector<char> m = std::vector<char>(SN); std::vector<int> st;
    std::vector<Pt> tr, th; std::vector<int> comp, bestComp;   // th: то же, но только кисть, если рука слилась с телом
    double quietUntil = 0, started = -1, lastBlob = -1, bigFrom = -1, bigAt = -1, closeAt = -1, born = -1; const uint16_t *cur = nullptr; bool palmDone = false;
    bool needFirm = false;   // музыка молчит: включаем только явно вытянутой ладонью
    char info[320] = "";   // числа последнего взмаха или почти-взмаха
    // +1: вправо для человека перед сенсором, -1: влево, 2: ладонь вперёд и подержали, 0: ничего.
    int frame(const uint16_t *d, double t) {
        if (started < 0) started = t;
        for (int i = 0; i < SN; i++) {
            float v = d[(i / SW * S + 1) * W + i % SW * S + 1]; float &q = ref[i];
            m[i] = 0;
            if (v < 450) continue;
            if (!q) q = v;
            m[i] = v < 1400 && v < q - 90;          // что-то появилось ближе, чем было
            q += (v - q) * (v < q ? .02f : .2f);
        }
        Pt best{t, 0, 0, 0, 0, 0, 0, 0};
        for (int i = 0; i < SN; i++) if (m[i]) {
            double sx = 0, sy = 0, sz = 0, sr = 0; comp.clear(); int n = 0, x0 = SW, x1 = 0, y0 = SH, y1 = 0; st.assign(1, i); m[i] = 0;
            while (!st.empty()) {
                int k = st.back(), x = k % SW, y = k / SW; st.pop_back(); comp.push_back(k);
                sx += x; sy += y; sz += d[(y * S + 1) * W + x * S + 1]; sr += ref[k]; n++;
                x0 = std::min(x0, x); x1 = std::max(x1, x); y0 = std::min(y0, y); y1 = std::max(y1, y);
                auto go = [&](int q) { if (m[q]) { m[q] = 0; st.push_back(q); } };
                if (x) go(k - 1); if (x < SW - 1) go(k + 1); if (y) go(k - SW); if (y < SH - 1) go(k + SW);
            }
            float z = sz / n, c = S * z / 585, a = n * c * c;   // площадь в мм2
            if (a > best.area) bestComp = comp, best = {t, (float)(sx / n - SW / 2) * c, (float)(sy / n - SH / 2) * c, z, a, (float)(sr / n) - z, (x1 - x0 + 1) * c, (y1 - y0 + 1) * c};
        }
        if (best.area < 5000) { if (t - lastBlob > .3) palmDone = false; return 0; }   // меньше ладони; руку убрали
        if (t - lastBlob > .3) born = t;
        lastBlob = t; cur = d;
        // Долго (дольше 2 с) перед сенсором что-то большое: человек придвинулся вплотную. Когда он отодвигается, от него
        // остаётся неподвижный «кусок» размером с ладонь, поэтому ещё 4 с после этого ладонь не засчитываем.
        if (best.area > 35000) { if (t - bigAt > .5) bigFrom = t; bigAt = t; if (t - bigFrom > 2) closeAt = t; }
        if (!tr.empty() && (t - tr.back().t > .12 || hypotf(best.x - tr.back().x, best.y - tr.back().y) > 220)) tr.clear(), th.clear();
        tr.push_back(best); th.push_back(hand(d, best));
        while (t - tr.front().t > .75) tr.erase(tr.begin());
        while (t - th.front().t > .75) th.erase(th.begin());
        if (t < quietUntil || t - started < 3 || tr.size() < 5) return 0;
        for (size_t i = 0; i + 4 < tr.size(); i++) {
            float dx = best.x - tr[i].x, dy = best.y - tr[i].y, path = 0, big = 0, small = 1e9; double dt = t - tr[i].t;
            if (std::abs(dx) < 170 || dt > .55) continue;
            for (size_t k = i; k < tr.size(); k++) { if (k > i) path += std::abs(tr[k].x - tr[k - 1].x); big = std::max(big, tr[k].area); small = std::min(small, tr[k].area); }
            // настоящие взмахи: 196-293 мм за 0,16-0,27 с; возврат руки и обычные движения медленнее 500 мм/с
            bool ok = std::abs(dx) > 190 && std::abs(dx) / dt > 750 && std::abs(dy) < .55f * std::abs(dx) && path < 1.35f * std::abs(dx) && big < 35000 && big < 3.2f * small;
            float front = ok ? body() - best.z : 0; ok = ok && front > 200;   // взмах рукой перед собой, а не поворот корпуса
            snprintf(info, sizeof info, "%s dx %.0f dy %.0f in %.2f s, path %.0f, area %.0f-%.0f cm2, z %.0f, x %.0f, ahead of body %.0f", ok ? "swipe" : "near", dx, dy, dt, path, small / 100, big / 100, best.z, tr[i].x, front);
            if (ok) { quietUntil = t + 1.3; tr.clear(); th.clear(); return dx < 0 ? 1 : -1; }   // камера смотрит навстречу: влево в кадре = вправо для вас
        }
        return palm(th.back(), t);
    }
    // Рука и наклонившееся тело сливаются в одно пятно. Берём самую близкую к сенсору часть (13 см вглубь)
    // и считаем её кистью, только если остальное пятно заметно дальше.
    Pt hand(const uint16_t *d, const Pt &b) {
        if (b.area < 25000) return b;
        auto z = [&](int k) { return (int)d[(k / SW * S + 1) * W + k % SW * S + 1]; };
        std::vector<int> v; for (int k : bestComp) v.push_back(z(k));
        std::nth_element(v.begin(), v.begin() + v.size() / 25, v.end()); int cut = v[v.size() / 25] + 130;
        double sx = 0, sy = 0, sz = 0, sr = 0, back = 0; int n = 0, x0 = SW, x1 = 0, y0 = SH, y1 = 0;
        for (int k : bestComp) { int q = z(k), x = k % SW, y = k / SW; if (q > cut) { back += q; continue; }
            n++; sx += x; sy += y; sz += q; sr += ref[k]; x0 = std::min(x0, x); x1 = std::max(x1, x); y0 = std::min(y0, y); y1 = std::max(y1, y); }
        int rest = (int)bestComp.size() - n;
        if (!n || !rest || back / rest - sz / n < 170) return b;
        float m = sz / n, c = S * m / 585;
        return {b.t, (float)(sx / n - SW / 2) * c, (float)(sy / n - SH / 2) * c, m, n * c * c, (float)(sr / n) - m, (x1 - x0 + 1) * c, (y1 - y0 + 1) * c};
    }
    // Расстояние до тела: середина всего, что обычно стоит ближе 1,4 м. С дальней стеной сравнивать нельзя:
    // локоть сбоку от тела тоже «на полтора метра ближе» неё. 0 = тела не видно.
    float body() {
        std::vector<float> nr; for (float q : ref) if (q > 450 && q < 1400) nr.push_back(q);
        if (nr.size() < 300) return 0;
        std::nth_element(nr.begin(), nr.begin() + nr.size() / 2, nr.end());
        return nr[nr.size() / 2];
    }
    // Сколько места вокруг пятна занято чем-то на той же глубине, %. У ладони на вытянутой руке должно быть мало. Пока только в журнал.
    int around(const Pt &b) {
        float c = S * b.z / 585; int cx = b.x / c + SW / 2, cy = b.y / c + SH / 2, rx = b.w / c / 2 + 1, ry = b.h / c / 2 + 1, n = 0, near = 0;
        for (int y = std::max(0, cy - ry - 5); y <= std::min(SH - 1, cy + ry + 5); y++) for (int x = std::max(0, cx - rx - 5); x <= std::min(SW - 1, cx + rx + 5); x++) {
            if (std::abs(x - cx) <= rx && std::abs(y - cy) <= ry) continue;
            int v = cur[(y * S + 1) * W + x * S + 1]; n++; near += v > 450 && v < b.z + 150; }
        return n ? near * 100 / n : 0;
    }
    // Ладонь к сенсору: компактное пятно заметно ближе тела, почти неподвижно 0,7 с.
    int palm(const Pt &b, double t) {
        if (palmDone || t - th.front().t < .7) return 0;
        float front = body() - b.z, rec = 0;
        for (auto &p : th) if (t - p.t < .3) rec = std::max(rec, std::max(hypotf(p.x - b.x, p.y - b.y), std::abs(p.z - b.z)));
        float mx = 0, ahead = 0, w = 0, h = 0, big = 0, small = 1e9;
        for (auto &p : th) { mx = std::max(mx, std::max(hypotf(p.x - b.x, p.y - b.y), std::abs(p.z - b.z))); ahead = std::max(ahead, p.ahead);
            w = std::max(w, p.w); h = std::max(h, p.h); big = std::max(big, p.area); small = std::min(small, p.area); }
        if (mx > 45 || ahead < 120) return 0;
        // Правой руке (для камеры слева, x < 150) хватает поднятой ладони. Левой нужно вытянуть: ей чаще чешутся или держат что-то у лица.
        bool strict = (front > 305 || (front > 240 && b.z < 670)) && big < 32000;
        bool easy = b.x < 150 && front > 190 && b.z < 800 && big < 25000;
        bool close = closeAt >= 0 && t - closeAt < 4;
        // Настоящие включения в журнале почти все ближе 660 мм от сенсора, ложные: 676-795 мм.
        bool firm = front > 240 && b.z < 660;
        bool ok = !close && (firm || !needFirm) && rec < 22 && ahead > 150 && w < 260 && h < 345 && big < 1.8f * small && (strict || easy);
        snprintf(info, sizeof info, "%s shift %.0f/%.0f, ahead of body %.0f, of background %.0f, size %.0fx%.0f, area %.0f-%.0f cm2, z %.0f, x %.0f, around %d%%, visible %.1f s%s%s", ok ? "palm" : "near-palm", mx, rec, front, ahead, w, h, small / 100, big / 100, b.z, b.x, around(b), t - born, close ? ", too close" : "", needFirm && !firm ? ", not enough to play" : "");
        if (!ok) return 0;
        palmDone = true; quietUntil = t + 1; tr.clear(); th.clear();
        return 2;
    }
};

// ---------- Kinect ----------
struct Kinect {
    std::mutex mu; std::vector<uint16_t> depth = std::vector<uint16_t>(W * H), raw = depth;
    uint64_t seq = 0; double last = 0;
    std::atomic<bool> run{true}, done{false}, live{false}, present{false};
    std::function<void(const uint16_t *)> sink; std::thread th;
    static void cb(freenect_device *d, void *p, uint32_t) {
        Kinect *k = (Kinect *)freenect_get_user(d);
        std::lock_guard<std::mutex> g(k->mu);
        k->sink((uint16_t *)p); k->seq++; k->last = now();
    }
    void start() { th = std::thread([this] { loop(); done = true; }); }
    void stop() { run = false; for (int i = 0; i < 30 && !done; i++) usleep(100000); if (done) th.join(); else th.detach(); }
    void pause(double s) { for (double t = now(); run && now() - t < s;) usleep(50000); }
    void loop() {
        while (run) {
            freenect_context *c = nullptr; freenect_device *d = nullptr;
            if (freenect_init(&c, nullptr) < 0) { pause(2); continue; }
            freenect_set_log_level(c, FREENECT_LOG_FATAL);
            freenect_select_subdevices(c, FREENECT_DEVICE_CAMERA);
            present = freenect_num_devices(c) > 0;
            if (present && freenect_open_device(c, &d, 0) >= 0) {
                freenect_set_user(d, this);
                freenect_set_depth_callback(d, cb);
                freenect_set_depth_mode(d, freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_DEPTH_MM));
                freenect_set_depth_buffer(d, raw.data());
                { std::lock_guard<std::mutex> g(mu); last = now(); }
                if (freenect_start_depth(d) >= 0) {
                    while (run) {
                        timeval tv{0, 200000};
                        if (freenect_process_events_timeout(c, &tv) < 0) break;
                        double l; { std::lock_guard<std::mutex> g(mu); l = last; }
                        if (now() - l > 4) break;
                        live = seq > 0 && now() - l < 1.5;
                    }
                    freenect_stop_depth(d);
                }
                live = false;
                freenect_close_device(d);
            }
            freenect_shutdown(c);
            pause(2);
        }
    }
};

// ---------- Система ----------
static double idleSeconds() { return CGEventSourceSecondsSinceLastEventType(kCGEventSourceStateHIDSystemState, kCGAnyInputEventType); }
static bool screenLocked() {
    NSDictionary *s = CFBridgingRelease(CGSessionCopyCurrentDictionary());
    return !s || [s[@"CGSSessionScreenIsLocked"] boolValue];
}
typedef int (*LockFn)(void);
static LockFn lockFn() {
    static LockFn f = [] { void *h = dlopen("/System/Library/PrivateFrameworks/login.framework/login", RTLD_LAZY);
                           return h ? (LockFn)dlsym(h, "SACLockScreenImmediate") : nullptr; }();
    return f;
}
static void lockScreen() {
    if (lockFn()) lockFn()();
    else [NSTask launchedTaskWithExecutableURL:[NSURL fileURLWithPath:@"/usr/bin/pmset"] arguments:@[@"displaysleepnow"] error:nil terminationHandler:nil];
}
static void wakeDisplay() { static IOPMAssertionID a = 0; IOPMAssertionDeclareUserActivity(CFSTR("Kinect Lock"), kIOPMUserActiveLocal, &a); }

// ---------- Музыка ----------
// Играет ли что-то: браузеры сообщают об этом системе, обычные плееры видны через CoreAudio.
static bool inCall = false;   // обновляется в musicPlaying()
static bool musicPlaying() {
    CFDictionaryRef all = nullptr; bool play = false, call = false;
    if (IOPMCopyAssertionsByProcess(&all) == kIOReturnSuccess && all) {
        NSDictionary *d = CFBridgingRelease(all);
        for (id pid in d) for (NSDictionary *a in d[pid]) {
            NSString *n = [a[@"AssertName"] description].lowercaseString ?: @"";
            if ([n containsString:@"webrtc"]) call = true;
            if ([n isEqualToString:@"playing audio"] || [n containsString:@"audio-playing"] || [n containsString:@"video-playing"]) play = true;
        }
    }
    inCall = call;
    if (call) return false;   // идёт звонок: не вмешиваемся
    if (play) return true;
    AudioObjectPropertyAddress a{kAudioHardwarePropertyProcessObjectList, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    UInt32 z = 0; AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &a, 0, nullptr, &z);
    std::vector<AudioObjectID> v(z / sizeof(AudioObjectID));
    if (v.empty() || AudioObjectGetPropertyData(kAudioObjectSystemObject, &a, 0, nullptr, &z, v.data())) return false;
    for (auto o : v) {
        UInt32 on = 0, s = sizeof on; a.mSelector = kAudioProcessPropertyIsRunningOutput;
        if (AudioObjectGetPropertyData(o, &a, 0, nullptr, &s, &on) || !on) continue;
        CFStringRef b = nullptr; s = sizeof b; a.mSelector = kAudioProcessPropertyBundleID;
        if (AudioObjectGetPropertyData(o, &a, 0, nullptr, &s, &b) || !b) continue;
        NSString *n = CFBridgingRelease(b);
        if ([@[@"com.apple.Music", @"com.spotify.client", @"org.videolan.vlc"] containsObject:n]) return true;
    }
    return false;
}
// Явные «пауза» и «играть» для текущего плеера, в том числе вкладки браузера. Это не переключатель,
// поэтому лишняя пауза ничего не включит.
enum { Play = 0, Pause = 1, Next = 4, Prev = 5 };
static bool media(int cmd) {
    typedef bool (*Fn)(int, CFDictionaryRef);
    static Fn f = [] { void *h = dlopen("/System/Library/PrivateFrameworks/MediaRemote.framework/MediaRemote", RTLD_LAZY);
                       return h ? (Fn)dlsym(h, "MRMediaRemoteSendCommand") : nullptr; }();
    return f && f(cmd, nullptr);
}

// ---------- Лампа: правила, без железа ----------
struct Lamp {
    enum Act { None, On, Off };
    bool manual = false, away = false; int prev = -1; double darkAt = -1, arriveAt = -1;
    // lux < 0: датчик недоступен (закрыта крышка). state: 1 горит, 0 нет, -1 неизвестно.
    Act tick(double t, int lux, int limit, int state, bool left, bool back, bool sitting) {
        if (left && !away) { away = true; manual = false; darkAt = arriveAt = -1; prev = state; return state ? Off : None; }
        if (away) { prev = state; if (!back) return None; away = false; arriveAt = t; }
        if (prev == 1 && state == 0) manual = true;    // выключили сами: не спорим до следующего ухода
        if (state == 1) manual = false;
        if (state >= 0) prev = state;
        bool dark = lux >= 0 && lux < limit;
        if (state != 0 || !dark || !sitting) darkAt = -1; else if (darkAt < 0) darkAt = t;
        if (arriveAt >= 0 && t - arriveAt > 15) arriveAt = -1;
        if (state != 0 || manual || !dark) return None;
        if (arriveAt >= 0 && t - arriveAt > 1) { arriveAt = -1; return On; }
        if (darkAt >= 0 && t - darkAt > 180) { darkAt = t; return On; }
        return None;
    }
};
static int readLux() {
    io_service_t c = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("IOPMrootDomain"));
    if (c) { id v = CFBridgingRelease(IORegistryEntryCreateCFProperty(c, CFSTR("AppleClamshellState"), nullptr, 0)); IOObjectRelease(c); if ([v boolValue]) return -1; }
    io_iterator_t it = 0; int lux = -1;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("AppleSPUVD6286"), &it)) return -1;
    while (io_service_t e = IOIteratorNext(it)) { id v = CFBridgingRelease(IORegistryEntryCreateCFProperty(e, CFSTR("CurrentLux"), nullptr, 0)); if (v) lux = [v intValue]; IOObjectRelease(e); }
    IOObjectRelease(it); return lux;
}
// Розетка Xiaomi по домашней сети. Ключ лежит в Связке ключей (kinect-lock-plug), адрес ищется по ID.
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
struct Plug {
    std::atomic<int> state{-1}, want{-1}; std::atomic<bool> on{true}, stop{false}, token{false}; std::atomic<uint32_t> addr{0}; std::atomic<int> err{0}; double wantAt = 0; uint32_t did = 0;
    uint8_t T[16], K[16], V[16]; int fd = -1, seq = 0; double searchAt = 0; std::thread th;
    void set(int v) { wantAt = now(); want = v; }
    bool loadToken() {
        NSTask *k = [NSTask new]; NSPipe *p = [NSPipe pipe]; k.executableURL = [NSURL fileURLWithPath:@"/usr/bin/security"];
        k.arguments = @[@"find-generic-password", @"-s", @"kinect-lock-plug", @"-a", @"token", @"-w"]; k.standardOutput = p; k.standardError = NSFileHandle.fileHandleWithNullDevice;
        if (![k launchAndReturnError:nil]) return false;
        NSString *s = [[NSString alloc] initWithData:[p.fileHandleForReading readDataToEndOfFile] encoding:NSUTF8StringEncoding]; [k waitUntilExit];
        if (k.terminationStatus || s.length < 32) return false;
        for (int i = 0; i < 16; i++) { unsigned v; if (sscanf(s.UTF8String + i * 2, "%2x", &v) != 1) return false; T[i] = v; }
        CC_MD5(T, 16, K); uint8_t b[32]; memcpy(b, K, 16); memcpy(b + 16, T, 16); CC_MD5(b, 32, V); return true;
    }
    void sendTo(uint32_t a, const void *d, size_t n) { sockaddr_in s{}; s.sin_family = AF_INET; s.sin_port = htons(54321); s.sin_addr.s_addr = a; err = sendto(fd, d, n, 0, (sockaddr *)&s, sizeof s) < 0 ? errno : 0; }
    void hello(uint32_t a) { uint8_t h[32]; memset(h, 255, 32); h[0] = 0x21; h[1] = 0x31; h[2] = 0; h[3] = 32; sendTo(a, h, 32); }
    // Ждёт пакет именно от нашей розетки; короткий = приветствие.
    int recvOur(uint8_t *b, bool hi, double wait) {
        double e = now() + wait; sockaddr_in a{};
        while (now() < e) { socklen_t l = sizeof a; int n = (int)recvfrom(fd, b, 2048, 0, (sockaddr *)&a, &l); uint32_t id;
            if (n < 32) continue; memcpy(&id, b + 8, 4); if (ntohl(id) == did && (n == 32) == hi) { addr = a.sin_addr.s_addr; return n; } }
        return 0;
    }
    bool search() {   // адрес сменился: спрашиваем всех соседей по домашней сети
        ifaddrs *l = nullptr; getifaddrs(&l); std::vector<uint32_t> nets;
        for (auto i = l; i; i = i->ifa_next) if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && !strncmp(i->ifa_name, "en", 2)) nets.push_back(ntohl(((sockaddr_in *)i->ifa_addr)->sin_addr.s_addr) & 0xffffff00);
        freeifaddrs(l); uint8_t b[2048];
        for (int k = 0; k < 2; k++) for (auto n : nets) { for (int i = 1; i < 255; i++) { hello(htonl(n + i)); if (i % 32 == 0) usleep(20000); } if (recvOur(b, true, 2)) return true; }
        return false;
    }
    NSDictionary *call(NSString *m, NSArray *params) {
        uint8_t h[2048], o[2048]; if (!addr) return nil;
        for (int k = 0; k < 3; k++) {
            hello(addr); if (!recvOur(h, true, 1)) continue;
            NSMutableData *j = [[NSJSONSerialization dataWithJSONObject:@{@"id": @(++seq), @"method": m, @"params": params} options:0 error:nil] mutableCopy]; [j appendBytes:"" length:1];
            uint8_t p[1024]; size_t n = 0;
            if (CCCrypt(kCCEncrypt, kCCAlgorithmAES, kCCOptionPKCS7Padding, K, 16, V, j.bytes, j.length, p + 32, sizeof p - 32, &n)) return nil;
            uint32_t ts; memcpy(&ts, h + 12, 4); ts = htonl(ntohl(ts) + 1); uint16_t len = htons(32 + n);
            p[0] = 0x21; p[1] = 0x31; memcpy(p + 2, &len, 2); memset(p + 4, 0, 4); memcpy(p + 8, h + 8, 4); memcpy(p + 12, &ts, 4); memcpy(p + 16, T, 16);
            uint8_t sum[16]; CC_MD5(p, (CC_LONG)(32 + n), sum); memcpy(p + 16, sum, 16); sendTo(addr, p, 32 + n);
            int g = recvOur(h, false, 1.5); if (g <= 32 || CCCrypt(kCCDecrypt, kCCAlgorithmAES, kCCOptionPKCS7Padding, K, 16, V, h + 32, g - 32, o, sizeof o, &n)) continue;
            while (n && !o[n - 1]) n--;
            NSDictionary *d = [NSJSONSerialization JSONObjectWithData:[NSData dataWithBytes:o length:n] options:0 error:nil];
            if ([d isKindOfClass:NSDictionary.class] && [d[@"id"] intValue] == seq) return d;
        }
        return nil;
    }
    void step() {
        if (!did) { sleep(5); return; }   // розетка не настроена
        if (!token) { token = loadToken(); if (!token) { sleep(30); return; } }
        if (fd < 0) { fd = socket(AF_INET, SOCK_DGRAM, 0); timeval tv{0, 200000}; setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv); seq = (int)(time(nullptr) % 9000); }
        int w = want;
        if (w >= 0 && now() - wantAt > 30) { want.compare_exchange_strong(w, -1); w = -1; }   // не щёлкаем с большим опозданием
        if (w >= 0) { NSDictionary *d = call(@"set_power", @[w ? @"on" : @"off"]);
            if ([[d[@"result"] description] containsString:@"ok"]) { state = w; want.compare_exchange_strong(w, -1); } }
        NSArray *q = call(@"get_prop", @[@"power"])[@"result"];
        if ([q isKindOfClass:NSArray.class] && q.count) state = [q[0] isEqual:@"on"]; 
        else { state = -1; if (now() > searchAt) { searchAt = now() + 60; search(); }
            close(fd); fd = -1; }   // сокет, открытый до разрешения macOS, может остаться заблокированным
    }
    void start() { th = std::thread([this] { while (!stop) { @autoreleasepool { if (on) step(); } for (int i = 0; i < 40 && !stop && want < 0; i++) usleep(100000); usleep(100000); } }); th.detach(); }
};
#pragma clang diagnostic pop
// ID и адрес розетки лежат в настройках программы (defaults, см. README), а не в коде.
static void plugDefaults(Plug &p) {
    [NSUserDefaults.standardUserDefaults registerDefaults:@{@"plugID": @0, @"plugIP": @"0.0.0.0", @"lamp": @YES, @"lux": @15}];
    p.did = (uint32_t)[NSUserDefaults.standardUserDefaults integerForKey:@"plugID"]; p.addr = inet_addr([NSUserDefaults.standardUserDefaults stringForKey:@"plugIP"].UTF8String);
}

// ---------- Строка меню ----------
@interface App : NSObject <NSApplicationDelegate, NSMenuDelegate>
@end
@implementation App {
    DepthFeed feed; Visual *visual; NSMenuItem *visualItem;
    Plug plug; Lamp lamp; NSMenuItem *lampItem, *lampNow; int lampSeen, lux; bool lampLocked; double luxAt, luxLog, awayAt, firmAt; uint32_t plugSaved;
    Kinect kin; Presence pr; Swipe sw; int swipe; double swipeAt, pollAt; BOOL palmPaused, sawSilent; NSMenuItem *swipeItem; NSStatusItem *item; NSMenuItem *state, *pauseItem; NSMenu *delays; NSPanel *hud; NSTextField *hudText;
    double pausedUntil; BOOL wasLive, wasLocked, wePaused; double warnEnd, logAt, testAt, noteUntil; NSMenuItem *musicItem, *loginItem; NSString *note;
}
- (void)applicationDidFinishLaunching:(NSNotification *)n {
    [NSUserDefaults.standardUserDefaults registerDefaults:@{@"delay": @60, @"music": @YES, @"swipe": @YES}];
    pr.delay = [NSUserDefaults.standardUserDefaults doubleForKey:@"delay"];
    item = [NSStatusBar.systemStatusBar statusItemWithLength:NSSquareStatusItemLength];
    NSMenu *m = [NSMenu new]; m.autoenablesItems = NO; m.delegate = self;
    state = [m addItemWithTitle:@"" action:nil keyEquivalent:@""]; state.enabled = NO;
    [m addItem:NSMenuItem.separatorItem];
    NSMenuItem *d = [m addItemWithTitle:@"Lock after" action:nil keyEquivalent:@""];
    delays = [NSMenu new];
    for (NSArray *p in @[@[@"15 seconds", @15], @[@"30 seconds", @30], @[@"1 minute", @60], @[@"2 minutes", @120]]) {
        NSMenuItem *i = [delays addItemWithTitle:p[0] action:@selector(setDelay:) keyEquivalent:@""]; i.target = self; i.tag = [p[1] intValue];
    }
    d.submenu = delays;
    pauseItem = [m addItemWithTitle:@"" action:@selector(togglePause) keyEquivalent:@""]; pauseItem.target = self;
    musicItem = [m addItemWithTitle:@"Pause music when locking" action:@selector(toggleMusic) keyEquivalent:@""]; musicItem.target = self;
    swipeItem = [m addItemWithTitle:@"Music gestures" action:@selector(toggleSwipe) keyEquivalent:@""]; swipeItem.target = self;
    visualItem = [m addItemWithTitle:@"Particle silhouette" action:@selector(toggleVisual) keyEquivalent:@""]; visualItem.target = self;
    lampItem = [m addItemWithTitle:@"Control the lamp" action:@selector(toggleLamp) keyEquivalent:@""]; lampItem.target = self;
    lampNow = [m addItemWithTitle:@"" action:@selector(lampSwitch) keyEquivalent:@""]; lampNow.target = self;
    [m addItemWithTitle:@"Test music pause" action:@selector(testMusic) keyEquivalent:@""].target = self;
    [m addItemWithTitle:@"Lock now" action:@selector(lockNow) keyEquivalent:@""].target = self;
    [m addItem:NSMenuItem.separatorItem];
    loginItem = [m addItemWithTitle:@"Open at login" action:@selector(toggleLogin) keyEquivalent:@""]; loginItem.target = self;
    [m addItemWithTitle:@"Quit" action:@selector(terminate:) keyEquivalent:@"q"].target = NSApp;
    item.menu = m;

    hud = [[NSPanel alloc] initWithContentRect:NSMakeRect(0, 0, 420, 90) styleMask:NSWindowStyleMaskBorderless | NSWindowStyleMaskNonactivatingPanel backing:NSBackingStoreBuffered defer:NO];
    hud.level = NSScreenSaverWindowLevel; hud.opaque = NO; hud.backgroundColor = NSColor.clearColor; hud.ignoresMouseEvents = YES;
    hud.collectionBehavior = NSWindowCollectionBehaviorCanJoinAllSpaces | NSWindowCollectionBehaviorFullScreenAuxiliary;
    NSVisualEffectView *v = [[NSVisualEffectView alloc] initWithFrame:hud.contentView.bounds];
    v.material = NSVisualEffectMaterialHUDWindow; v.state = NSVisualEffectStateActive; v.wantsLayer = YES; v.layer.cornerRadius = 18; v.layer.masksToBounds = YES;
    hudText = [NSTextField labelWithString:@""]; hudText.font = [NSFont systemFontOfSize:20 weight:NSFontWeightMedium]; hudText.alignment = NSTextAlignmentCenter;
    hudText.frame = NSMakeRect(10, 30, 400, 30); [v addSubview:hudText]; hud.contentView = v;

    Presence *p = &pr; Swipe *w = &sw; int *got = &swipe; double *at = &swipeAt; DepthFeed *fd = &feed; visual = [[Visual alloc] initWithFeed:fd];
    kin.sink = [=](const uint16_t *f) { p->frame(f); fd->push(f); if (int g = w->frame(f, now())) { *got = g; *at = now(); } };
    plugDefaults(plug); plugSaved = plug.addr; lampSeen = -2; plug.on = [NSUserDefaults.standardUserDefaults boolForKey:@"lamp"]; plug.start();
    kin.start();
    NSTimer *t = [NSTimer timerWithTimeInterval:.2 target:self selector:@selector(tick) userInfo:nil repeats:YES];
    [NSRunLoop.mainRunLoop addTimer:t forMode:NSRunLoopCommonModes];
    [self tick];
}
- (void)tick {
    double t = now(); bool locked = screenLocked(), live = kin.live; Presence::Act a = Presence::None; int hand = 0; NSString *si = nil; double sAt = 0;
    if (pausedUntil && t > pausedUntil) pausedUntil = 0;
    {
        std::lock_guard<std::mutex> g(kin.mu);
        hand = swipe; swipe = 0; sAt = swipeAt; if (sw.info[0]) { si = @(sw.info); sw.info[0] = 0; }
        // Нет данных или пауза: никогда не блокируем.
        if (!live || pausedUntil || !wasLive) { pr.reset(t); pr.warned = false; }
        else a = pr.tick(t, idleSeconds(), locked);
    }
    if (si && !locked) [self log:si];
    if (t > firmAt) { firmAt = t + 1; bool silent = palmPaused || !musicPlaying(); std::lock_guard<std::mutex> g(kin.mu); sw.needFirm = silent; }
    if (hand && !locked && !pausedUntil && [NSUserDefaults.standardUserDefaults boolForKey:@"swipe"]) {
        // Жест не считается, если в этот момент работали мышью или клавиатурой.
        bool busy = idleSeconds() < (t - sAt) + .4, play = musicPlaying();
        [self log:[NSString stringWithFormat:@"gesture %@ busy %d playing %d", hand == 2 ? @"palm" : hand > 0 ? @"next" : @"prev", busy, play]];
        if (!busy && hand == 2) {
            // Сразу после паузы датчик звука ещё пару секунд говорит «играет», поэтому помним, что паузу поставили мы.
            bool lag = palmPaused && !sawSilent, open = [NSRunningApplication runningApplicationsWithBundleIdentifier:@"com.apple.Music"].count > 0;
            NSString *did = @"ignored";
            if (inCall) did = @"ignored, call";
            else if (play && !lag) { palmPaused = YES; sawSilent = NO; media(Pause); did = @"pause"; firmAt = 0; [self say:@"⏸  Paused"]; noteUntil = t + 1.5; }
            else if (palmPaused || open) { palmPaused = NO; media(Play); did = @"play"; [self say:@"▶  Playing"]; noteUntil = t + 1.5; }
            [self log:[@"action " stringByAppendingString:did]];
        } else if (!busy && play && !palmPaused) { media(hand > 0 ? Next : Prev); [self say:hand > 0 ? @"⏭  Next track" : @"⏮  Previous track"]; noteUntil = t + 1.5; }
    }
    // Если после паузы ладонью музыку включили вручную, забываем про паузу.
    if (palmPaused && t > pollAt) { pollAt = t + 1; bool p = musicPlaying(); if (!p) sawSilent = YES; else if (sawSilent) palmPaused = NO; }
    if (live != wasLive) [self log:live ? @"kinect on" : @"kinect off"];
    wasLive = live;
    double quiet = t - pr.lastAlive;
    if (a) [self log:@[@"", @"warn", @"cancel", @"LOCK", @"wake"][a]];
    else if (live && !locked && quiet > 8 && t > logAt) { logAt = t + 5;
        [self log:[NSString stringWithFormat:@"quiet %.0fs input %.0fs moving %d similar %.2f of %d", quiet, idleSeconds(), pr.moving, pr.similar, pr.tot]]; }
    if (a == Presence::Warn) { warnEnd = t + pr.warnFor; }
    if (a == Presence::Lock) { [hud orderOut:nil];
        if (self.music && !palmPaused && musicPlaying()) wePaused = media(Pause);
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 300 * NSEC_PER_MSEC), dispatch_get_main_queue(), ^{ lockScreen(); });
    }
    // Продолжаем после разблокировки, только если музыка играла, когда мы блокировали.
    if (wasLocked && !locked && wePaused) { wePaused = NO; media(Play); }
    wasLocked = locked;
    if (testAt && t > testAt) { testAt = 0; media(Play); [self say:@"Music should be playing again"]; }
    if (a == Presence::Wake) wakeDisplay();
    if (visual.visible) [visual setPaused:locked];
    [self lampTick:t locked:locked live:live && !pausedUntil act:a];
    if (pr.warned && !locked) {
        hudText.stringValue = [NSString stringWithFormat:@"Locking in %d… Move to cancel", std::max(1, (int)ceil(warnEnd - t))];
        if (!hud.visible) {
            NSRect s = NSScreen.mainScreen.visibleFrame;
            [hud setFrameOrigin:NSMakePoint(NSMidX(s) - 210, NSMaxY(s) - 150)]; [hud orderFrontRegardless];
        }
    } else if (t < noteUntil) {
        hudText.stringValue = note;
        if (!hud.visible) { NSRect s = NSScreen.mainScreen.visibleFrame; [hud setFrameOrigin:NSMakePoint(NSMidX(s) - 210, NSMaxY(s) - 150)]; [hud orderFrontRegardless]; }
    } else if (hud.visible) [hud orderOut:nil];
    NSString *sym = pausedUntil ? @"pause.circle" : !live ? @"questionmark.circle" : pr.warned ? @"lock.fill" : @"person.fill.viewfinder";
    if (![item.button.image.accessibilityDescription isEqualToString:sym]) item.button.image = [NSImage imageWithSystemSymbolName:sym accessibilityDescription:sym];
}
- (void)lampTick:(double)t locked:(bool)locked live:(bool)ok act:(Presence::Act)a {
    if (t > luxAt) { luxAt = t + 1; lux = readLux(); }
    int st = plug.state;
    if (st != lampSeen) { lampSeen = st; [self log:[NSString stringWithFormat:@"lamp %@ lux %d", st < 0 ? @"unknown" : st ? @"on" : @"off", lux]]; }
    if (t > luxLog) { luxLog = t + (st < 0 ? 15 : 600); [self log:[NSString stringWithFormat:@"lux %d lamp %d net %d token %d", lux, st, (int)plug.err, (int)plug.token]]; }
    if (plug.addr != plugSaved) { plugSaved = plug.addr; in_addr x{plugSaved}; [NSUserDefaults.standardUserDefaults setObject:@(inet_ntoa(x)) forKey:@"plugIP"]; [self log:@"plug address changed"]; }
    if (!plug.on) return;
    // Ушли: сработала блокировка, либо экран заблокирован вручную и минуту никого не видно.
    bool left = a == Presence::Lock || (ok && locked && pr.quietSince >= 0 && t - pr.quietSince > 60);
    // Вернулись = экран разблокирован: просто подошедшему лампу не зажигаем.
    bool back = !locked && t - awayAt > 3 && (lampLocked || idleSeconds() < 1);
    lampLocked = locked;
    bool was = lamp.away;
    Lamp::Act l = lamp.tick(t, lux, (int)[NSUserDefaults.standardUserDefaults integerForKey:@"lux"], st, left, back, !locked);
    if (lamp.away && !was) awayAt = t;
    if (l) { plug.set(l == Lamp::On); [self log:[NSString stringWithFormat:@"lamp -> %@ lux %d", l == Lamp::On ? @"on" : @"off", lux]]; }
}
// Значок может не поместиться в строке меню. Повторный запуск (Spotlight, Finder) открывает меню у курсора.
- (BOOL)applicationShouldHandleReopen:(NSApplication *)a hasVisibleWindows:(BOOL)v {
    [self log:@"menu opened by relaunch"];
    dispatch_async(dispatch_get_main_queue(), ^{ [NSApp activateIgnoringOtherApps:YES]; [self->item.menu popUpMenuPositioningItem:nil atLocation:NSEvent.mouseLocation inView:nil]; });
    return NO;
}
- (void)toggleVisual { if (visual.visible) [visual close]; else if (![visual open]) [self say:@"Metal is not available"]; }
- (void)toggleLamp { bool v = !plug.on; plug.on = v; lamp = Lamp(); [NSUserDefaults.standardUserDefaults setBool:v forKey:@"lamp"]; }
- (void)lampSwitch { plug.set(plug.state != 1); }
// Журнал: только числа, ~/Library/Logs/KinectLock.log, не больше 1 МБ.
- (void)log:(NSString *)m {
    NSString *p = [NSHomeDirectory() stringByAppendingPathComponent:@"Library/Logs/KinectLock.log"];
    NSDateFormatter *f = [NSDateFormatter new]; f.dateFormat = @"yyyy-MM-dd HH:mm:ss";
    bool big = [NSFileManager.defaultManager attributesOfItemAtPath:p error:nil].fileSize > 1000000;
    if (FILE *o = fopen(p.fileSystemRepresentation, big ? "w" : "a")) { fprintf(o, "%s %s\n", [f stringFromDate:NSDate.date].UTF8String, m.UTF8String); fclose(o); }
}
- (void)menuNeedsUpdate:(NSMenu *)m {
    double q = now() - pr.lastAlive;
    state.title = pausedUntil ? [NSString stringWithFormat:@"Paused, %d min left", (int)ceil((pausedUntil - now()) / 60)]
        : !kin.live ? (kin.present ? @"Kinect is busy or starting" : @"Kinect not found, locking is off")
        : q < 3 ? @"I can see you" : [NSString stringWithFormat:@"No movement for %d s", (int)q];
    pauseItem.title = pausedUntil ? @"Resume" : @"Pause for 1 hour";
    swipeItem.state = [NSUserDefaults.standardUserDefaults boolForKey:@"swipe"]; musicItem.state = self.music; loginItem.state = SMAppService.mainAppService.status == SMAppServiceStatusEnabled; 
    visualItem.state = visual.visible; lampItem.state = plug.on; lampNow.enabled = plug.on && plug.state >= 0;
    lampNow.title = !plug.on ? @"Lamp" : plug.state == 1 ? @"Turn lamp off" : plug.state == 0 ? @"Turn lamp on" : plug.token ? @"Lamp: plug not responding" : @"Lamp: plug not set up";
    for (NSMenuItem *i in delays.itemArray) i.state = i.tag == (int)pr.delay;
}
- (void)setDelay:(NSMenuItem *)i { std::lock_guard<std::mutex> g(kin.mu); pr.delay = i.tag; [NSUserDefaults.standardUserDefaults setDouble:i.tag forKey:@"delay"]; }
- (void)togglePause { pausedUntil = pausedUntil ? 0 : now() + 3600; }
- (BOOL)music { return [NSUserDefaults.standardUserDefaults boolForKey:@"music"]; }
- (void)toggleMusic { [NSUserDefaults.standardUserDefaults setBool:!self.music forKey:@"music"]; }
- (void)toggleSwipe { NSUserDefaults *u = NSUserDefaults.standardUserDefaults; [u setBool:![u boolForKey:@"swipe"] forKey:@"swipe"]; }
- (void)toggleLogin {
    SMAppService *s = SMAppService.mainAppService; NSError *e;
    bool ok = s.status == SMAppServiceStatusEnabled ? [s unregisterAndReturnError:&e] : [s registerAndReturnError:&e];
    if (!ok) [self say:@"Failed, see Login Items"];
}
- (void)say:(NSString *)s { note = s; noteUntil = now() + 4; }
- (void)testMusic {
    if (!musicPlaying()) { [self say:@"Nothing is playing"]; return; }
    media(Pause); testAt = now() + 4; [self say:@"Pausing for 4 seconds…"];
}
- (void)lockNow { lockScreen(); }
- (void)applicationWillTerminate:(NSNotification *)n { kin.stop(); }
@end

// ---------- Проверка логики на искусственных сценах, в ускоренном времени ----------
struct Sim {
    Presence p; bool wall = false; double t = 0, input = 0; std::mt19937 r{7}; std::vector<uint16_t> f = std::vector<uint16_t>(W * H);
    std::normal_distribution<float> noise{0, 3};
    // who: 0 пусто (кресло осталось), 1 человек слегка шевелится, 2 сидит совершенно неподвижно
    std::string run(double sec, int who, bool typing, bool locked = false) {
        std::string out; double s = t;
        for (; t - s < sec; t += .2) {
            float sway = who == 1 ? 14 * sinf(t * 1.3f) : 0;
            for (int k = 0; k < 2; k++) {
                for (int y = 0; y < H; y += 2) for (int x = 0; x < W; x += 2) {
                    float d = wall && x < 400 ? 1200 + x * .6f + 6 * sinf(t * 2 + (x / 16) * 1.7f + (y / 16) * 2.3f) : 3000;            // близкая стена, как в комнате
                    if (wall && t < 2) d += 60 * sinf(t * 9 + x * .01f);          // скачки при запуске сенсора
                    if (x > 260 && x < 560 && y > 120) d = 1150;                       // кресло
                    if (who && x > 300 && x < 520 && y > 170) d = 900 + sway;          // человек
                    if (x < 150 && y > 380) d = 800;                                   // стол
                    f[y * W + x] = (r() % 40 == 0) ? 0 : (uint16_t)(d + noise(r) * d / 1000);
                }
                p.frame(f.data());
            }
            if (typing) input = t;
            auto a = p.tick(t, t - input, locked);
            const char *n[] = {"", "warn", "cancel", "LOCK", "wake"};
            if (a) out += std::string(n[a]) + "@" + std::to_string((int)round(t - s)) + " ";
            if (a == Presence::Lock) locked = true;
        }
        return out;
    }
};
static std::string swipeSim(int kind, bool silent = false) {
    Swipe w; w.needFirm = silent; std::vector<uint16_t> f(W * H); std::mt19937 r{3}; std::normal_distribution<float> nz{0, 3}; std::string out;
    for (int n = 0; n < (kind == 20 ? 300 : 240); n++) {
        double t = n / 30.; float hx = 0, hy = 240, hw = 0, hh = 90, lean = 0, u = std::clamp((float)(t - 5) / .35f, 0.f, 1.f), slow = std::clamp((float)(t - 5) / 2, 0.f, 1.f);
        if (t > 4.5 && t < 5.8) {
            if (kind == 10) { hx = 450 - 185 * std::clamp((float)(t - 5) / .18f, 0.f, 1.f); hw = 45; }   // короткий быстрый, как в журнале
            if (kind == 0) { hx = 520 - 330 * u; hw = 45; }                  // взмах вправо для человека
            if (kind == 1) { hx = 190 + 330 * u; hw = 45; }                  // влево
            if (kind == 3) { hx = 350; hy = 420 - 330 * u; hw = 45; }        // поднял руку
            if (kind == 7 || kind == 8) { hx = 400 + 4 * sinf(t * 5); hw = kind == 7 ? 45 : 200; hh = kind == 7 ? 70 : 100; }   // ладонь; что-то большое
            if (kind == 11) { hx = 150; hw = 75; hh = 45; }                    // локоть сбоку от тела
            if (kind == 12) { hx = 400 + 28 * std::max(0., 5 - t); hw = 45; hh = 70; }   // настоящая ладонь: ещё доезжает и дрожит
            if (kind == 19) { hx = 330; hw = 45; hh = 70; }                    // правая поднята, не вытянута (как в 20:08)
            if (kind == 13) { hx = 530; hw = 45; hh = 70; }                    // почесался (как в 18:36)
            if (kind == 14) { hx = 520 - 330 * u; hw = 80; hh = 110; }         // повернулся корпусом
            if (kind == 15) { hx = 400; hw = 100; hh = 90; }                   // встаёт из-за стола (как в 19:10)
            if (kind == 16) { hx = 400; hw = 45; hh = 70; }                    // ладонь не до конца вытянута (как в 19:13)
            if (kind == 9) { hx = 400; hw = 45; hh = 70; }                     // рука у лица
            if (kind == 5) { hx = 600 - 130 * u; hw = 10 + 130 * u; hh = 40; }   // потянулся за кружкой
        }
        if (kind == 2 && t > 4.5 && t < 7) { hx = 520 - 330 * slow; hw = 45; }     // медленно провёл
        if (kind == 17 && t > 4.4) { lean = 130; if (t > 4.5 && t < 6) { hx = 400; hy = 260; hw = 45; hh = 70; } }   // наклонился и показал ладонь
        if (kind == 20 && t > 4.4) { lean = t < 8 ? 330 : 0; if (t > 8.5) { hx = 330; hy = 260; hw = 45; hh = 70; } }   // долго сидел вплотную, отодвинулся, остался «кусок»
        if (kind == 18 && t > 4.4) lean = 330;                                // просто придвинулся всем телом
        if (kind == 4 && t > 5) lean = 250 * u;                               // наклонился всем телом
        if (kind == 6 && t > 4.5 && t < 5.7) { hx = t < 5.35 ? 520 - 330 * u : 190 + 330 * std::min(1., (t - 5.35) / .3); hw = 45; }  // взмах и возврат
        for (int y = 1; y < H; y += 4) for (int x = 1; x < W; x += 4) {
            float d = x > 250 && x < 560 && y > 140 ? (kind == 13 ? 1046 : 900) - lean : 2500;
            if (hw && std::abs(x - hx) < hw && std::abs(y - hy) < hh) d = kind == 9 ? 780 : kind == 11 ? 850 : kind == 7 || kind == 12 ? 540 : kind == 13 ? 795 : kind == 19 ? 690 : kind == 16 ? 640 : kind == 17 ? 540 : kind == 15 ? 580 : kind == 14 ? 760 : 680;
            f[y * W + x] = r() % 40 ? d + nz(r) * d / 1000 : 0;
        }
        if (int g = w.frame(f.data(), t)) out += g == 2 ? "palm@5 " : g > 0 ? "next@5 " : "prev@5 ";
    }
    return out;
}
static int selftest() {
    int bad = 0;
    auto check = [&](const char *name, std::string got, std::string want) {
        while (!got.empty() && got.back() == ' ') got.pop_back();
        // события те же и в том же порядке, время с допуском 1 с
        auto parse = [](const std::string &v) { std::vector<std::pair<std::string, int>> o; size_t i = 0;
            while (i < v.size()) { size_t at = v.find('@', i), e = std::min(v.find(' ', at), v.size()); o.push_back({v.substr(i, at - i), atoi(v.c_str() + at + 1)}); i = e + 1; } return o; };
        auto g = parse(got), w = parse(want); bool ok = g.size() == w.size();
        for (size_t i = 0; ok && i < g.size(); i++) ok = g[i].first == w[i].first && abs(g[i].second - w[i].second) <= 1; bad += !ok; printf("%s  %s: [%s]%s\n", ok ? "ok  " : "FAIL", name, got.c_str(), ok ? "" : (" want [" + want + "]").c_str());
    };
    { Sim s; check("typing", s.run(60, 1, true), ""); check("reading, moving a little, 10 min", s.run(600, 1, false), "");
      check("left, chair stays", s.run(70, 0, false), "warn@55 LOCK@60"); check("empty while locked", s.run(60, 0, false, true), "");
      check("came back", s.run(20, 1, false, true), "wake@1"); }
    { Sim s; s.run(60, 1, true); check("still for 100 s", s.run(100, 2, false), ""); }
    { Sim s; s.run(60, 1, true); s.run(57, 0, false); check("came back during countdown", s.run(20, 1, false), "cancel@0"); }
    { Sim s; s.run(60, 1, true); check("typing out of view", s.run(120, 0, true), ""); }
    const char *sn[] = {"swipe right", "swipe left", "slow hand movement", "raised a hand", "leaned in", "reached for a mug", "swipe and hand return", "palm held", "large object", "hand near face", "short fast swipe", "elbow at the side", "shaky palm", "scratching with left hand", "turned the torso", "standing up from the desk", "palm not fully extended", "leaned in and showed palm", "moved whole body closer", "right hand raised", "sat very close, then moved back"};
    const char *sw[] = {"next@5", "prev@5", "", "", "", "", "next@5", "palm@5", "", "", "next@5", "", "palm@5", "", "", "", "palm@5", "palm@5", "", "palm@5", ""};
    for (int i = 0; i < 21; i++) check(sn[i], swipeSim(i), sw[i]);
    for (int i : {7, 16, 17}) check((std::string("music silent: ") + sn[i]).c_str(), swipeSim(i, true), "palm@5");
    for (int i : {13, 19, 20}) check((std::string("music silent: ") + sn[i]).c_str(), swipeSim(i, true), "");
    { Sim s; s.wall = true; s.run(60, 1, true); auto o = s.run(70, 0, false); printf("      similar to a person: %.2f, blocks %d\n", s.p.similar, s.p.tot);
      check("left, wall nearby", o, "warn@55 LOCK@60"); }
    // Лампа. Сцена: список отрезков {секунд, люкс, рука: -1 никто, 0/1 выключили/включили сами, ушёл, вернулся, сидит}
    struct Seg { double sec; int lux, hand; bool left, back; };
    auto lampSim = [](int state, std::vector<Seg> v) { Lamp l; std::string out; double t = 100, b = 100;
        for (auto &g : v) { if (g.hand >= 0) state = g.hand; bool first = true;
            for (double e = t + g.sec; t < e; t += .2) { auto a = l.tick(t, g.lux, 15, state, g.left && first, g.back && first, !l.away); first = false;
                if (a) { state = a == Lamp::On; out += (state ? "on@" : "off@") + std::to_string((int)(t - b)) + " "; } } }
        return out; };
    check("lamp: left and came back in the dark", lampSim(1, {{60, 5, -1, 0, 0}, {60, 2, -1, 1, 0}, {60, 2, -1, 0, 1}}), "off@60 on@121");
    check("lamp: came back, bright", lampSim(1, {{60, 300, -1, 0, 0}, {60, 300, -1, 1, 0}, {600, 300, -1, 0, 1}}), "off@60");
    check("lamp: got dark while sitting", lampSim(0, {{60, 100, -1, 0, 0}, {400, 4, -1, 0, 0}}), "on@240");
    check("lamp: brief shadow", lampSim(0, {{60, 100, -1, 0, 0}, {100, 4, -1, 0, 0}, {600, 100, -1, 0, 0}}), "");
    check("lamp: turned off by hand, dark", lampSim(1, {{60, 4, -1, 0, 0}, {900, 3, 0, 0, 0}}), "");
    check("lamp: turned off by hand, left, came back", lampSim(1, {{60, 4, -1, 0, 0}, {60, 3, 0, 0, 0}, {60, 3, -1, 1, 0}, {60, 3, -1, 0, 1}}), "on@181");
    check("lamp: lid closed", lampSim(0, {{600, -1, -1, 0, 0}}), "");
    check("lamp: plug not responding", lampSim(-1, {{600, 2, -1, 0, 0}}), "");
    return bad;
}

int main(int argc, char **argv) {
    @autoreleasepool {
        std::string a = argc > 1 ? argv[1] : "";
        if (a == "--selftest") { printf("lock function: %s, music playing: %d\n", lockFn() ? "found" : "MISSING, fallback pmset", musicPlaying()); return selftest(); }
        if (a == "--login-on") {
            NSError *e; bool ok = [SMAppService.mainAppService registerAndReturnError:&e];
            printf("register %d status %ld (1 = enabled) %s\n", ok, (long)SMAppService.mainAppService.status, e.description.UTF8String ?: ""); return !ok;
        }
        if (a == "--map") {   // карта: где видно движение (0-9, доля времени) и расстояние в дециметрах
            static Kinect k; static Presence p; k.sink = [](const uint16_t *f) { p.frame(f); }; k.start();
            double s = now(), n = argc > 2 ? atof(argv[2]) : 12; int c = 0; std::vector<int> hit(GN); std::vector<float> amp(GN);
            while (now() - s < n) { usleep(200000); std::lock_guard<std::mutex> g(k.mu); if (!k.live || now() - s < 4) { p.reset(now()); continue; }
                p.tick(now(), 99, false); if (p.nh < 6) continue; c++;
                auto &x = p.hist[(p.nh - 1) % 4], &y = p.hist[p.nh % 4];
                for (int i = 0; i < GN; i++) if (x[i] > 0 && y[i] > 0) { float d = std::abs(x[i] - y[i]); hit[i] += d > Presence::limit(x[i]); amp[i] = std::max(amp[i], d); } }
            auto &x = p.hist[(p.nh - 1) % 4];
            for (int y = 0; y < GH; y++) { for (int q = 0; q < GW; q++) { int i = y * GW + q; putchar(x[i] <= 0 ? ' ' : hit[i] ? '0' + std::min(9, hit[i] * 10 / std::max(c, 1)) : '.'); }
                printf("  |  "); for (int q = 0; q < GW; q += 2) { int i = y * GW + q; if (x[i] > 0) printf("%2d", (int)(x[i] / 100)); else printf("  "); }
                printf("  |  "); for (int q = 0; q < GW; q += 4) printf("%4d", (int)std::min(amp[y * GW + q], 999.f)); puts(""); }
            k.stop(); return 0;
        }
        if (a == "--visual-shot" && argc > 2) return visualShot(@(argv[2]), argc > 3 ? atof(argv[3]) : 6, argc > 4 ? atoi(argv[4]) : 1920, argc > 5 ? atoi(argv[5]) : 1080);
        if (a == "--lamp") {   // проверка связи: состояние; с "search" ещё и поиск по сети с нуля
            static Plug p; plugDefaults(p); if (argc > 2) p.addr = 0; p.step(); p.step(); in_addr x{p.addr};
            printf("token %d state %d address %s lux %d\n", (int)p.token, (int)p.state, inet_ntoa(x), readLux()); return p.state < 0; }
        if (a == "--simdebug") { Sim s; s.wall = true; s.run(60, 1, true); for (int i = 0; i < 14; i++) { auto o = s.run(5, 0, false);
            printf("%d s moving %d quiet %.1f similar %.2f %s\n", (i + 1) * 5, s.p.moving, s.t - s.p.lastAlive, s.p.similar, o.c_str()); } return 0; }
        if (a == "--stats") {   // только числа, ничего не блокирует
            static Kinect k; static Presence p; k.sink = [](const uint16_t *f) { p.frame(f); }; k.start();
            double s = now(), n = argc > 2 ? atof(argv[2]) : 20; int i = 0, mx = 0, hits = 0;
            while (now() - s < n) { usleep(200000); std::lock_guard<std::mutex> g(k.mu); if (!k.live) continue;
                auto act = p.tick(now(), idleSeconds(), screenLocked()); mx = std::max(mx, p.moving); hits += p.runs >= 2;
                if (++i % 10 == 0) { printf("%4.0fs max moving %3d, motion %d/10, input idle %.0fs, similar %.2f of %d act %d\n", now() - s, mx, hits, idleSeconds(), p.similar, p.tot, act); fflush(stdout); mx = hits = 0; } }
            k.stop(); return 0;
        }
        [NSApplication sharedApplication]; NSApp.activationPolicy = NSApplicationActivationPolicyAccessory;
        static App *app = [App new]; NSApp.delegate = app; [NSApp run];
    }
}
