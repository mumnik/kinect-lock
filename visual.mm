// Силуэт из частиц (Metal). Идея и код из отдельной программы kinect-silhouette.
#import "visual.h"
#import <MetalKit/MetalKit.h>
#include <algorithm>
#include <cmath>
#include <thread>

static const int W = 640, H = 480, FW = 160, FH = 120;
static const int kParticles = 180000, kSpawn = 32768;
static double now() { return CACurrentMediaTime(); }
void DepthFeed::push(const uint16_t *d) {
    if (!on) return;
    std::lock_guard<std::mutex> g(mu); memcpy(depth.data(), d, W * H * 2); seq++; last = now();
}

// ---------- Глубина -> силуэт и поле движения ----------
namespace {
struct Spawn { float x, y, depth, edge; };
struct Vision {
    std::vector<float> mask = std::vector<float>(W * H);
    std::vector<uint16_t> bg = std::vector<uint16_t>(W * H);
    std::vector<float> cur = std::vector<float>(FW * FH), prev = cur, fx = cur, fy = cur, tmp = cur;
    std::vector<__fp16> field = std::vector<__fp16>(FW * FH * 4);
    std::vector<Spawn> spawn;
    std::vector<int> cand;
    bool hasBg = false, first = true;
    double bgAt = 0;
    int bgLeft = 0, slice = 1200;
    double lastT = 0;
    uint32_t rs = 12345;
    uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }

    void blur(std::vector<float> &a, int r) {
        for (int y = 0; y < FH; y++) for (int x = 0; x < FW; x++) {
            float s = 0; for (int k = -r; k <= r; k++) s += a[y * FW + std::clamp(x + k, 0, FW - 1)];
            tmp[y * FW + x] = s / (2 * r + 1);
        }
        for (int y = 0; y < FH; y++) for (int x = 0; x < FW; x++) {
            float s = 0; for (int k = -r; k <= r; k++) s += tmp[std::clamp(y + k, 0, FH - 1) * FW + x];
            a[y * FW + x] = s / (2 * r + 1);
        }
    }
    void forgetBg() { hasBg = false; bgAt = 0; bgLeft = 0; }
    void process(const std::vector<uint16_t> &d) {
        if (bgAt && now() >= bgAt) { bgAt = 0; bgLeft = 45; std::fill(bg.begin(), bg.end(), 0); hasBg = false; }
        if (bgLeft) {
            for (int i = 0; i < W * H; i++) bg[i] = std::max(bg[i], d[i]);
            if (--bgLeft == 0) hasBg = true;
        }
        std::fill(cur.begin(), cur.end(), 0.f);
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
            int i = y * W + x, m = d[i];
            float &o = mask[i];
            if (!m) o *= .85f;   // нет данных: гасим плавно, чтобы контур не мигал
            else {
                bool in = m > 450 && (hasBg && bg[i] ? m < 4000 && m < bg[i] - std::max(90, m / 18) : m < slice);
                o += ((in ? 1.f : 0.f) - o) * .6f;
            }
            cur[(y / 4) * FW + (W - 1 - x) / 4] += o / 16;   // зеркально, как в зеркале
        }
        blur(cur, 1); blur(cur, 1);
        double t = now();
        float dt = std::clamp((float)(t - lastT), .02f, .1f);
        lastT = t;
        if (first) { prev = cur; first = false; }
        std::vector<float> nx(FW * FH), ny(FW * FH);
        for (int y = 1; y < FH - 1; y++) for (int x = 1; x < FW - 1; x++) {
            int i = y * FW + x;
            float mt = (cur[i] - prev[i]) / dt;
            if (std::abs(mt) < 1.2f) continue;
            float gx = (cur[i + 1] - cur[i - 1]) * 60, gy = -(cur[i + FW] - cur[i - FW]) * 60;
            float k = -mt / (gx * gx + gy * gy + 6);
            float vx = k * gx, vy = k * gy, l = hypotf(vx, vy);
            if (l > 3) { vx *= 3 / l; vy *= 3 / l; }
            nx[i] = vx; ny[i] = vy;
        }
        blur(nx, 3); blur(ny, 3);
        for (int i = 0; i < FW * FH; i++) { fx[i] += (nx[i] * 2 - fx[i]) * .5f; fy[i] += (ny[i] * 2 - fy[i]) * .5f; }
        prev = cur;

        cand.clear();
        int lo = 9999, hi = 0;
        for (int y = 0; y < H; y += 2) for (int x = 0; x < W; x += 2) {
            int i = y * W + x;
            float c = cur[(y / 4) * FW + (W - 1 - x) / 4];
            if (mask[i] < .5f || c < .4f) continue;
            cand.push_back(i);
            if (c < .8f) { cand.push_back(i); cand.push_back(i); cand.push_back(i); }  // контур плотнее
            if (d[i]) { lo = std::min(lo, (int)d[i]); hi = std::max(hi, (int)d[i]); }
        }
        spawn.clear();
        if (cand.size() > 400) {
            float span = std::max(250, std::min(hi - lo, 900));
            for (int k = 0; k < kSpawn; k++) {
                int i = cand[rnd() % cand.size()], x = i % W, y = i / W;
                float jx = (rnd() % 1000) / 500.f - 1, jy = (rnd() % 1000) / 500.f - 1;
                float z = d[i] ? std::clamp((d[i] - lo) / span, 0.f, 1.f) : .5f;
                float c = cur[(y / 4) * FW + (W - 1 - x) / 4];
                spawn.push_back({(W / 2 - x + jx) / H, (H / 2 - y + jy) / H, z, c < .8f ? 1.f : 0.f});
            }
        }
        for (int i = 0; i < FW * FH; i++) {
            field[i * 4] = cur[i]; field[i * 4 + 1] = fx[i]; field[i * 4 + 2] = fy[i]; field[i * 4 + 3] = 0;
        }
    }
};


// ---------- Metal ----------
struct Uniforms { float dt, t, aspect, px; uint32_t nspawn, frame; int32_t palette; float gain, zoom; };
NSString *kShader = @R"(
#include <metal_stdlib>
using namespace metal;
struct U { float dt, t, aspect, px; uint nspawn, frame; int palette; float gain, zoom; };
struct P { float2 pos, vel; float life, depth, edge, heat; };
struct S { float x, y, depth, edge; };
static uint h(uint x) { x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; return x ^ (x >> 16); }
static float r01(thread uint &s) { s = h(s + 0x9e3779b9U); return float(s >> 8) / 16777216.0; }
static float pot(float2 p, float t) {
    return sin(p.x * 5.1 + t * .7) * cos(p.y * 4.3 - t * .5) + .5 * sin(p.x * 11.3 - t * 1.1 + p.y * 3.) * cos(p.y * 9.7 + t * .9)
         + .25 * sin(p.x * 23. + p.y * 17. + t * 1.7);
}
static float2 curl(float2 p, float t) {
    const float e = .01;
    return float2(pot(p + float2(0, e), t) - pot(p - float2(0, e), t), pot(p - float2(e, 0), t) - pot(p + float2(e, 0), t)) / (2 * e) * .12;
}
kernel void step_(device P *ps [[buffer(0)]], constant U &u [[buffer(1)]], device const S *sp [[buffer(2)]],
                  texture2d<float> f [[texture(0)]], uint id [[thread_position_in_grid]]) {
    constexpr sampler sm(filter::linear, address::clamp_to_zero);
    P p = ps[id];
    uint s = h(id * 7919U + u.frame * 104729U);
    if (p.life <= 0) {
        if (u.nspawn > 0 && r01(s) < .25) {
            S q = sp[uint(r01(s) * u.nspawn) % u.nspawn];
            p.pos = float2(q.x, q.y); p.depth = q.depth; p.edge = q.edge;
            float2 fl = f.sample(sm, float2(p.pos.x * .75 + .5, .5 - p.pos.y)).yz;
            float a = r01(s) * 6.2832;
            p.vel = fl * .6 + float2(cos(a), sin(a)) * .02;
            p.life = .35 + 1.5 * r01(s) * r01(s) + .3 * r01(s);
            p.heat = saturate(length(fl) * .8);
        }
    } else {
        float3 c = f.sample(sm, float2(p.pos.x * .75 + .5, .5 - p.pos.y)).xyz;
        float in = smoothstep(.2, .7, c.x), sp2 = length(c.yz);
        p.vel += (curl(p.pos, u.t) * mix(1.1, .25, in) + float2(0, .3) * (1 - in)) * u.dt;
        p.vel += (c.yz * 1.1 - p.vel) * saturate(sp2 * 9 * u.dt);
        p.vel *= exp(-u.dt * mix(.9, 3.5, in));
        p.pos += p.vel * u.dt;
        p.life -= u.dt * mix(.75, 1., in);
        p.heat = max(p.heat * exp(-u.dt * 1.8), saturate(sp2 * .8));
    }
    ps[id] = p;
}
struct V { float4 pos [[position]]; float size [[point_size]]; float3 col; };
static float3 pal(int k, float x) {
    float3 a, b, c;
    if (k == 0)      { a = float3(.10,.75,1.); b = float3(.25,.25,1.); c = float3(1.,.35,.75); }
    else if (k == 1) { a = float3(1.,.75,.25); b = float3(1.,.28,.06); c = float3(1.,.95,.7); }
    else if (k == 2) { a = float3(.35,1.,.6);  b = float3(.05,.55,.65); c = float3(.9,1.,.35); }
    else             { a = float3(.9,.93,1.);  b = float3(.4,.47,.6);  c = float3(1.,1.,1.); }
    return x < 1 ? mix(a, b, x) : mix(b, c, x - 1);
}
vertex V pv(uint id [[vertex_id]], device const P *ps [[buffer(0)]], constant U &u [[buffer(1)]]) {
    P p = ps[id]; V o;
    if (p.life <= 0) { o.pos = float4(9, 9, 0, 1); o.size = 0; o.col = 0; return o; }
    o.pos = float4(p.pos.x * 2 * u.zoom / u.aspect, p.pos.y * 2 * u.zoom - (1 - u.zoom), 0, 1);   // узкий экран: мельче, прижато к низу
    o.size = max(1.5, u.px * (.0019 + .0016 * p.heat));
    float3 c = mix(pal(u.palette, p.depth), pal(u.palette, 2), p.heat * .8);
    o.col = c * saturate(p.life * 2.5) * u.gain * (1 + 1.3 * p.edge + 1.5 * p.heat) * (1.15 - .6 * p.depth);
    return o;
}
fragment float4 pf(V v [[stage_in]], float2 c [[point_coord]]) {
    return float4(v.col * smoothstep(.5, .1, length(c - .5)), 0);
}
struct Q { float4 pos [[position]]; float2 uv; };
vertex Q qv(uint i [[vertex_id]]) {
    float2 p = float2((i << 1) & 2, i & 2);
    return { float4(p * 2 - 1, 0, 1), float2(p.x, 1 - p.y) };
}
fragment float4 fadef(Q q [[stage_in]], constant float &a [[buffer(0)]]) { return float4(0, 0, 0, a); }
fragment float4 showf(Q q [[stage_in]], texture2d<float> t [[texture(0)]]) {
    constexpr sampler sm(filter::linear);
    float3 c = 1 - exp(-t.sample(sm, q.uv).rgb);
    float2 d = q.uv - .5;
    return float4(c + float3(.008,.009,.018) * (1 - dot(d, d)), 1);
}
)";

}

@interface VisualRenderer : NSObject <MTKViewDelegate>
@property(nonatomic, copy) void (^tick)(void);
@end
@implementation VisualRenderer {
@public
    DepthFeed *kin; Vision vis; int palette; uint64_t frames;
    id<MTLDevice> dev; id<MTLCommandQueue> q;
    id<MTLComputePipelineState> cs; id<MTLRenderPipelineState> pPts, pFade, pShow;
    id<MTLBuffer> parts, spawns[3]; id<MTLTexture> fields[3], accum;
    int ring; uint64_t seen; double last, t0; std::vector<uint16_t> buf;
}
- (id<MTLRenderPipelineState>)pipe:(id<MTLLibrary>)l v:(NSString *)v f:(NSString *)f fmt:(MTLPixelFormat)fmt blend:(int)b {
    MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
    d.vertexFunction = [l newFunctionWithName:v]; d.fragmentFunction = [l newFunctionWithName:f];
    MTLRenderPipelineColorAttachmentDescriptor *a = d.colorAttachments[0];
    a.pixelFormat = fmt;
    if (b) {
        a.blendingEnabled = YES;
        a.sourceRGBBlendFactor = MTLBlendFactorOne;
        a.destinationRGBBlendFactor = b == 1 ? MTLBlendFactorOne : MTLBlendFactorOneMinusSourceAlpha;
    }
    NSError *e; id<MTLRenderPipelineState> p = [dev newRenderPipelineStateWithDescriptor:d error:&e];
    if (!p) NSLog(@"%@", e);
    return p;
}
- (instancetype)initWithDevice:(id<MTLDevice>)d feed:(DepthFeed *)k {
    self = [super init]; dev = d; kin = k; q = [d newCommandQueue]; buf.resize(W * H);
    NSError *e; id<MTLLibrary> l = [d newLibraryWithSource:kShader options:nil error:&e];
    if (!l) { NSLog(@"%@", e); return nil; }
    cs = [d newComputePipelineStateWithFunction:[l newFunctionWithName:@"step_"] error:&e];
    pPts = [self pipe:l v:@"pv" f:@"pf" fmt:MTLPixelFormatRGBA16Float blend:1];
    pFade = [self pipe:l v:@"qv" f:@"fadef" fmt:MTLPixelFormatRGBA16Float blend:2];
    pShow = [self pipe:l v:@"qv" f:@"showf" fmt:MTLPixelFormatBGRA8Unorm blend:0];
    if (!cs || !pPts || !pFade || !pShow) return nil;
    parts = [d newBufferWithLength:kParticles * 32 options:MTLResourceStorageModeShared];
    memset(parts.contents, 0, parts.length);
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float width:FW height:FH mipmapped:NO];
    for (int i = 0; i < 3; i++) {
        spawns[i] = [d newBufferWithLength:kSpawn * sizeof(Spawn) options:MTLResourceStorageModeShared];
        fields[i] = [d newTextureWithDescriptor:td];
        std::vector<__fp16> z(FW * FH * 4);
        [fields[i] replaceRegion:MTLRegionMake2D(0, 0, FW, FH) mipmapLevel:0 withBytes:z.data() bytesPerRow:FW * 8];
    }
    t0 = last = now();
    return self;
}
- (void)update {
    bool fresh = false; double lf;
    { std::lock_guard<std::mutex> g(kin->mu); lf = kin->last;
      if (kin->seq != seen) { seen = kin->seq; buf = kin->depth; fresh = true; } }
    if (fresh) {
        vis.process(buf);
        ring = (ring + 1) % 3;
        if (!vis.spawn.empty()) memcpy(spawns[ring].contents, vis.spawn.data(), vis.spawn.size() * sizeof(Spawn));
        [fields[ring] replaceRegion:MTLRegionMake2D(0, 0, FW, FH) mipmapLevel:0 withBytes:vis.field.data() bytesPerRow:FW * 8];
    } else if (now() - lf > 1) vis.spawn.clear();   // связь пропала: силуэт рассеивается
}
- (void)encode:(id<MTLCommandBuffer>)cb pass:(MTLRenderPassDescriptor *)out w:(NSUInteger)w h:(NSUInteger)ht {
    [self update];
    double t = now(); float dt = std::min(t - last, 1 / 20.0); last = t;
    MTLRenderPassDescriptor *ap = [MTLRenderPassDescriptor new];
    ap.colorAttachments[0].loadAction = MTLLoadActionLoad;
    if (!accum || accum.width != w || accum.height != ht) {
        MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float width:w height:ht mipmapped:NO];
        td.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead; td.storageMode = MTLStorageModePrivate;
        accum = [dev newTextureWithDescriptor:td];
        ap.colorAttachments[0].loadAction = MTLLoadActionClear;
    }
    ap.colorAttachments[0].texture = accum; ap.colorAttachments[0].storeAction = MTLStoreActionStore;
    float fade = 1 - expf(-dt * 9);
    Uniforms u{dt, (float)(t - t0), (float)w / ht, (float)ht, (uint32_t)vis.spawn.size(), (uint32_t)frames, palette,
               .55f * fade * std::clamp(sqrtf(vis.cand.size() / 14000.f), .8f, 2.2f), std::clamp((float)w / ht / .9f, .6f, 1.f)};
    id<MTLComputeCommandEncoder> c = [cb computeCommandEncoder];
    [c setComputePipelineState:cs];
    [c setBuffer:parts offset:0 atIndex:0]; [c setBytes:&u length:sizeof u atIndex:1];
    [c setBuffer:spawns[ring] offset:0 atIndex:2]; [c setTexture:fields[ring] atIndex:0];
    [c dispatchThreads:MTLSizeMake(kParticles, 1, 1) threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
    [c endEncoding];
    id<MTLRenderCommandEncoder> r = [cb renderCommandEncoderWithDescriptor:ap];
    [r setRenderPipelineState:pFade]; [r setFragmentBytes:&fade length:4 atIndex:0];
    [r drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [r setRenderPipelineState:pPts]; [r setVertexBuffer:parts offset:0 atIndex:0]; [r setVertexBytes:&u length:sizeof u atIndex:1];
    [r drawPrimitives:MTLPrimitiveTypePoint vertexStart:0 vertexCount:kParticles];
    [r endEncoding];
    r = [cb renderCommandEncoderWithDescriptor:out];
    [r setRenderPipelineState:pShow]; [r setFragmentTexture:accum atIndex:0];
    [r drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [r endEncoding];
    frames++;
}
- (void)drawInMTKView:(MTKView *)v {
    MTLRenderPassDescriptor *p = v.currentRenderPassDescriptor;
    if (p && v.currentDrawable) {
        id<MTLCommandBuffer> cb = [q commandBuffer];
        [self encode:cb pass:p w:v.drawableSize.width h:v.drawableSize.height];
        [cb presentDrawable:v.currentDrawable]; [cb commit];
    }
    if (self.tick) self.tick();
}
- (void)mtkView:(MTKView *)v drawableSizeWillChange:(CGSize)s {}
// Проверка без окна: рисует заданное время и сохраняет последний кадр.
- (void)shot:(NSString *)path seconds:(double)sec w:(int)sw h:(int)sh {
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:sw height:sh mipmapped:NO];
    td.usage = MTLTextureUsageRenderTarget; td.storageMode = MTLStorageModeShared;
    id<MTLTexture> t = [dev newTextureWithDescriptor:td];
    double s = now(), work = 0, worst = 0;
    while (now() - s < sec) @autoreleasepool {
        double a = now();
        MTLRenderPassDescriptor *p = [MTLRenderPassDescriptor new];
        p.colorAttachments[0].texture = t; p.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTLCommandBuffer> cb = [q commandBuffer];
        [self encode:cb pass:p w:sw h:sh]; [cb commit]; [cb waitUntilCompleted];
        double e = now() - a; work += e; if (frames > 10) worst = std::max(worst, e);
        if (e < 1 / 60.) usleep((1 / 60. - e) * 1e6);
    }
    printf("render frames %llu avg %.1f ms worst %.1f ms | depth frames %llu | silhouette points %zu\n",
           frames, work / frames * 1000, worst * 1000, seen, vis.cand.size());
    NSBitmapImageRep *b = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:sw pixelsHigh:sh bitsPerSample:8 samplesPerPixel:4
                            hasAlpha:YES isPlanar:NO colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:sw * 4 bitsPerPixel:32];
    [t getBytes:b.bitmapData bytesPerRow:sw * 4 fromRegion:MTLRegionMake2D(0, 0, sw, sh) mipmapLevel:0];
    for (int i = 0; i < sw * sh; i++) std::swap(b.bitmapData[i * 4], b.bitmapData[i * 4 + 2]);
    [[b representationUsingType:NSBitmapImageFileTypePNG properties:@{}] writeToFile:path atomically:YES];
}
@end

// ---------- Окно ----------
@interface VisualWindow : NSWindow
@end
@implementation VisualWindow
- (BOOL)canBecomeKeyWindow { return YES; }
@end
@interface VisualView : MTKView
@property(nonatomic, copy) BOOL (^onKey)(unsigned short);
@end
@implementation VisualView
- (BOOL)acceptsFirstResponder { return YES; }
- (BOOL)acceptsFirstMouse:(NSEvent *)e { return YES; }
- (void)keyDown:(NSEvent *)e { if (!self.onKey || !self.onKey(e.keyCode)) [super keyDown:e]; }
@end

@implementation Visual { DepthFeed *feed; VisualRenderer *r; VisualWindow *win; VisualView *view; NSTextField *label; double hintUntil; BOOL help; }
- (instancetype)initWithFeed:(DepthFeed *)f { self = [super init]; feed = f; return self; }
- (BOOL)visible { return win.visible; }
- (void)setPaused:(BOOL)p { if (view && view.paused != p) view.paused = p; }
- (BOOL)open {
    if (win.visible) return YES;
    if (!win) {
        id<MTLDevice> dev = MTLCreateSystemDefaultDevice(); if (!dev) return NO;
        r = [[VisualRenderer alloc] initWithDevice:dev feed:feed]; if (!r) return NO;
        [NSUserDefaults.standardUserDefaults registerDefaults:@{@"visualRange": @1200}];
        r->vis.slice = std::clamp((int)[NSUserDefaults.standardUserDefaults integerForKey:@"visualRange"], 700, 4000);
        r->palette = std::clamp((int)[NSUserDefaults.standardUserDefaults integerForKey:@"visualColor"], 0, 3);
        view = [[VisualView alloc] initWithFrame:NSMakeRect(0, 0, 800, 600) device:dev];
        view.colorPixelFormat = MTLPixelFormatBGRA8Unorm; view.preferredFramesPerSecond = 60; view.paused = YES; view.delegate = r;
        label = [NSTextField wrappingLabelWithString:@""]; label.selectable = NO;
        label.textColor = [NSColor colorWithWhite:1 alpha:.8]; label.font = [NSFont systemFontOfSize:18];
        label.translatesAutoresizingMaskIntoConstraints = NO; [view addSubview:label];
        [NSLayoutConstraint activateConstraints:@[[label.leadingAnchor constraintEqualToAnchor:view.leadingAnchor constant:32],
            [label.trailingAnchor constraintLessThanOrEqualToAnchor:view.trailingAnchor constant:-32],
            [label.bottomAnchor constraintEqualToAnchor:view.bottomAnchor constant:-28]]];
        __weak Visual *me = self;
        r.tick = ^{ [me refresh]; };
        view.onKey = ^BOOL(unsigned short k) { return [me key:k]; };
        win = [[VisualWindow alloc] initWithContentRect:view.frame styleMask:NSWindowStyleMaskBorderless backing:NSBackingStoreBuffered defer:NO];
        win.releasedWhenClosed = NO; win.backgroundColor = NSColor.blackColor; win.contentView = view;
        win.level = NSMainMenuWindowLevel + 1; win.collectionBehavior = NSWindowCollectionBehaviorCanJoinAllSpaces | NSWindowCollectionBehaviorStationary;
    }
    // Вертикальный экран подходит лучше всего, иначе главный.
    NSScreen *s = NSScreen.mainScreen; for (NSScreen *x in NSScreen.screens) if (x.frame.size.height > x.frame.size.width) { s = x; break; }
    [win setFrame:s.frame display:YES];
    feed->on = true; view.paused = NO; help = YES; hintUntil = now() + 12;
    [NSApp activateIgnoringOtherApps:YES]; [win makeKeyAndOrderFront:nil]; [win makeFirstResponder:view];
    return YES;
}
- (void)close { feed->on = false; view.paused = YES; [win orderOut:nil]; }
- (void)nextScreen {
    NSArray<NSScreen *> *a = NSScreen.screens; NSUInteger i = win.screen ? [a indexOfObject:win.screen] : 0;
    [win setFrame:a[i == NSNotFound ? 0 : (i + 1) % a.count].frame display:YES];
}
- (BOOL)key:(unsigned short)k {   // коды клавиш, поэтому раскладка не важна
    Vision &v = r->vis; NSUserDefaults *u = NSUserDefaults.standardUserDefaults;
    switch (k) {
        case 53: [self close]; break;                                        // Esc
        case 45: [self nextScreen]; break;                                   // N
        case 49: r->palette = (r->palette + 1) % 4; [u setInteger:r->palette forKey:@"visualColor"]; break;   // пробел
        case 11: v.forgetBg(); v.bgAt = now() + 6; break;                    // B
        case 33: case 30: v.forgetBg(); v.slice = std::clamp(v.slice + (k == 30 ? 100 : -100), 700, 4000);
                 [u setInteger:v.slice forKey:@"visualRange"]; hintUntil = now() + 3; help = NO; break;       // [ ]
        case 4: help = !(help && now() < hintUntil); hintUntil = help ? now() + 3600 : 0; break;              // H
        default: return NO;
    }
    return YES;
}
- (void)refresh {
    Vision &v = r->vis; NSString *s = @""; double last; { std::lock_guard<std::mutex> g(feed->mu); last = feed->last; }
    if (now() - last > 2) s = @"Waiting for Kinect…";
    else if (v.bgAt) s = [NSString stringWithFormat:@"Step out of view: %d", (int)ceil(v.bgAt - now())];
    else if (v.bgLeft) s = @"Learning the empty room…";
    else if (now() < hintUntil)
        s = help ? @"Space: color    N: next display    [ ]: range\nB: learn the empty room    H: help    Esc: close"
                 : [NSString stringWithFormat:@"Range: %.1f m", v.slice / 1000.0];
    if (![label.stringValue isEqualToString:s]) label.stringValue = s;
}
@end

int visualShot(NSString *path, double seconds, int w, int h) {
    static DepthFeed feed; feed.on = true; std::atomic<bool> stop{false};
    std::thread th([&] {
        std::vector<uint16_t> b(W * H);
        double begin = now();
        while (!stop) {
            bool empty = now() - begin < 3;   // сначала пустая комната со «столом»
            float t = (float)now(), cx = 320 + 70 * sinf(t * .8f), a = 1.2f * sinf(t * 2.5f);
            auto cap = [&](float x, float y, float x0, float y0, float x1, float y1, float r) {
                float dx = x1 - x0, dy = y1 - y0;
                float u = std::clamp(((x - x0) * dx + (y - y0) * dy) / (dx * dx + dy * dy), 0.f, 1.f);
                return hypotf(x - x0 - u * dx, y - y0 - u * dy) < r;
            };
            for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
                bool in = hypotf(x - cx, y - 110) < 34 || cap(x, y, cx, 190, cx, 270, 46) ||
                          cap(x, y, cx - 20, 290, cx - 45, 450, 20) || cap(x, y, cx + 20, 290, cx + 45, 450, 20) ||
                          cap(x, y, cx - 40, 175, cx - 150, 175 - 110 * sinf(a), 15) ||
                          cap(x, y, cx + 40, 175, cx + 150, 175 + 110 * sinf(a), 15);
                b[y * W + x] = in && !empty ? 900 + abs(x - (int)cx) : x > 500 && y > 330 ? 1150 : 3000;
            }
            feed.push(b.data());
            usleep(33000);
        }
    });
    VisualRenderer *r = [[VisualRenderer alloc] initWithDevice:MTLCreateSystemDefaultDevice() feed:&feed];
    if (r) [r shot:path seconds:seconds w:w h:h];
    stop = true; th.join();
    return r && r->vis.cand.size() > 400 ? 0 : 1;
}
