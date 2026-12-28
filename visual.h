// Силуэт из частиц: рисует человека перед Kinect. Кадры глубины отдаёт main.mm, сам Kinect здесь не открывается.
#import <Cocoa/Cocoa.h>
#include <atomic>
#include <mutex>
#include <vector>

struct DepthFeed {
    std::mutex mu; std::vector<uint16_t> depth = std::vector<uint16_t>(640 * 480);
    uint64_t seq = 0; double last = 0; std::atomic<bool> on{false};
    void push(const uint16_t *d);   // дёшево: ничего не делает, пока визуал закрыт
};
@interface Visual : NSObject
- (instancetype)initWithFeed:(DepthFeed *)feed;
@property(nonatomic, readonly) BOOL visible;
- (BOOL)open;                       // NO, если Metal недоступен
- (void)close;
- (void)setPaused:(BOOL)paused;     // экран заблокирован: не рисуем
@end
// Проверка без окна и без Kinect: искусственная фигура, последний кадр в PNG.
int visualShot(NSString *path, double seconds, int w, int h);
