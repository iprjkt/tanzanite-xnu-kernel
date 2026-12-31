/*
 * HakiosCCFix.dylib — clean, focused companion enhancements for CCAster on HakiOS (MT6789 / iOS 16.5).
 *
 * Leaves CCAster's native paging, tile management, and rendering completely intact while adding:
 *  1. Authentic iOS 18 Power Menu on CCAster's top-right Power button ("slide to reboot to Android"
 *     with automatic /private/var save, shimmering glint text, heavy dark blur, Respring & Lock
 *     quick actions, and thin-X translucent Cancel button).
 *  2. Flexible tile resizing: shifts origin cleanly near right/bottom edges or center-column split
 *     and reflows colliding neighbor tiles into valid aligned free slots (or next page if full),
 *     plus expanded bottom-right resize handle hitboxes and 60fps rasterized drag proxies.
 *  3. Media Player 4x6 & 4x7 sizes with authentic Apple Expanded Media Player layout (big centered
 *     square artwork, left-aligned title/subtitle, scrubber, transport + AirPlay row, volume slider).
 *  4. Connectivity fixes: eliminates the lingering dark platter box when dismissing Expanded
 *     Connectivity, and enables resizing Connectivity (2x2, 4x2, 4x4, 4x6) with responsive layout.
 *  5. Effortless dragging of Volume & Brightness sliders in Edit Mode (bypasses slider hit-testing
 *     and tracking while editing so CCAster drags slider tiles on the first touch).
 */

#import <CoreFoundation/CoreFoundation.h>
#import <CoreGraphics/CoreGraphics.h>
#import <Foundation/Foundation.h>
#import <QuartzCore/QuartzCore.h>
#import <UIKit/UIKit.h>
#import <mach-o/dyld.h>
#import <objc/message.h>
#import <objc/runtime.h>
#import <spawn.h>
#import <sys/sysctl.h>
#import <unistd.h>

extern char **environ;

typedef struct CCUILayoutSize {
    NSUInteger width;
    NSUInteger height;
} CCUILayoutSize;

typedef struct CCUILayoutPoint {
    NSUInteger x;
    NSUInteger y;
} CCUILayoutPoint;

#define CCFIX_GRID_COLS 4
#define CCFIX_GRID_ROWS 8
#define CCFIX_MAX_PAGES 16

static NSInteger const kCCFixPowerButtonTag = 181002;
static NSInteger const kCCFixEditBlockerTag = 181017;
static NSInteger const kCCFixRemoveButtonTag = 181018;
static NSInteger const kCCFixEditShieldTag = 181021;
static NSInteger const kCCFixResizeButtonTag = 181022;
static NSUInteger const kCCFixGridCols = CCFIX_GRID_COLS;
static NSUInteger const kCCFixGridRows = CCFIX_GRID_ROWS;
static NSUInteger const kCCFixMaxPages = CCFIX_MAX_PAGES;

static NSString *const kCCFixNowPlayingID = @"com.apple.mediaremote.controlcenter.nowplaying";
static NSString *const kCCFixConnectivityID = @"com.apple.control-center.ConnectivityModule";
static NSString *const kCCFixDisplayID = @"com.apple.control-center.DisplayModule";
static NSString *const kCCFixAudioID = @"com.apple.mediaremote.controlcenter.audio";
static CFStringRef const kCCFixPrefsDomain = CFSTR("com.futur3sn0w.ccaster.preferences");
static CFStringRef const kCCFixHiddenFixedKey = CFSTR("HakiosHiddenFixedModules");

static __weak UIViewController *gCCFixOverlay = nil;
static __weak UIView *gCCFixPowerOverlay = nil;
static UIWindow *gCCFixPowerWindow = nil;
static NSMutableSet<NSString *> *gCCFixHiddenFixed = nil;
static NSMutableSet<NSString *> *gCCFixStockFixedIds = nil;
static NSHashTable<UIGestureRecognizer *> *gCCFixDisabledEditGestures = nil;
static NSHashTable<UIGestureRecognizer *> *gCCFixDisabledDismissGestures = nil;
static BOOL gCCFixConnectivityModalExpanded = NO;
static BOOL gCCFixNowPlayingModalExpanded = NO;
static BOOL gCCFixIsEditing = NO;
static __weak UIGestureRecognizer *gCCFixActiveModulePanGR = nil;
static __weak UIGestureRecognizer *gCCFixActiveResizePanGR = nil;
static BOOL gCCFixInModulePanBegan = NO;
static BOOL gCCFixInFlexibleResize = NO;
static BOOL gCCFixInstalled = NO;
static BOOL gCCFixMRUHooked = NO;
static BOOL gCCFixMRUHeaderHooked = NO;
static BOOL gCCFixMRULabelHooked = NO;
static BOOL gCCFixMRUCCViewHooked = NO;
static BOOL gCCFixConnHooked = NO;
static BOOL gCCFixSlidersHooked = NO;
static BOOL gCCFixOverlayCloseHooked = NO;
static BOOL gCCFixFixedModulesHooked = NO;
static BOOL gCCFixCCStateHooked = NO;
static uintptr_t gCCFixCCAsterBase = 0;
static BOOL gCCFixCCAsterVerified = NO;
static CFTimeInterval gCCFixCCLastOpenTime = 0.0;

static void (*orig_installOnOverlay)(id, SEL, UIViewController *);
static void (*orig_ccDidChangeState)(id, SEL, id, NSUInteger);
static void (*orig_resizePanned)(id, SEL, UIGestureRecognizer *);
static void (*orig_beginPresPanDiscovery)(id, SEL, UIViewController *, id);
static void (*orig_presPanLinkFired)(id, SEL, CADisplayLink *);
static void (*orig_presPanDiscoveryLinkFired)(id, SEL, CADisplayLink *);
static void (*orig_pagePanned)(id, SEL, UIGestureRecognizer *);
static void (*orig_installQuickAccess)(id, SEL, UIViewController *);
static void (*orig_ignoreTap)(id, SEL, id);
static void (*orig_powerHeld)(id, SEL, UIGestureRecognizer *);
static UIButton *(*orig_removeButtonAtPoint)(id, SEL, CGPoint, UIViewController *);
static void (*orig_removeTapped)(id, SEL, UIButton *);
static void (*orig_addModuleToCC)(id, SEL, NSString *);
static NSArray<NSString *> *(*orig_orderedFixedIds)(id, SEL);
static NSArray<NSString *> *(*orig_orderedUserEnabledFixedIds)(id, SEL);
static void (*orig_modulePanned)(id, SEL, UIGestureRecognizer *);
static BOOL (*orig_pointHitsEditChrome)(id, SEL, CGPoint, UIViewController *, BOOL);
static BOOL (*orig_hitBtnPointInside)(UIButton *, SEL, CGPoint, UIEvent *);
static UIView *(*orig_shieldHitTest)(UIView *, SEL, CGPoint, UIEvent *);
static void (*orig_shieldSetUIE)(UIView *, SEL, BOOL);
static UIView *(*orig_snapshotAfterUpdates)(UIView *, SEL, BOOL);
static CCUILayoutSize (*orig_resizeCandidate)(id, SEL, NSString *, CCUILayoutSize, CCUILayoutSize, CGPoint);
static CGRect (*orig_liveResizeFrame)(id, SEL, NSString *, CCUILayoutSize, CCUILayoutSize, CGRect, CGPoint);
static BOOL (*orig_applyGridResize)(id, SEL, NSString *, CCUILayoutSize, UIViewController *);
static BOOL (*orig_supportsResizing)(id, SEL, NSString *);
static void (*orig_setEditPresentation)(id, SEL, BOOL, UIViewController *, BOOL);
static void (*orig_setEditing)(id, SEL, BOOL);
static void (*orig_dismissEditing)(id, SEL);
static void (*orig_applyEditingToModule)(id, SEL, UIViewController *, BOOL);
static BOOL (*orig_shouldReceiveTouch)(id, SEL, UIGestureRecognizer *, UITouch *);
static void (*orig_mruLayoutSubviews)(UIView *, SEL);
static void (*orig_mruHeaderLayoutSubviews)(UIView *, SEL);
static void (*orig_mruLabelLayoutSubviews)(UIView *, SEL);
static void (*orig_mruCCViewLayoutSubviews)(UIView *, SEL);
static void (*orig_connViewDidLayout)(UIViewController *, SEL);
static UIView *(*orig_baseSliderHitTest)(UIView *, SEL, CGPoint, UIEvent *);
static BOOL (*orig_baseSliderPointInside)(UIView *, SEL, CGPoint, UIEvent *);
static BOOL (*orig_baseSliderBeginTrack)(UIControl *, SEL, UITouch *, UIEvent *);
static BOOL (*orig_baseSliderContTrack)(UIControl *, SEL, UITouch *, UIEvent *);
static UIView *(*orig_contSliderHitTest)(UIView *, SEL, CGPoint, UIEvent *);
static UIView *(*orig_mruSliderHitTest)(UIView *, SEL, CGPoint, UIEvent *);
static void (*orig_willOpenExpanded)(id, SEL, id, id);
static void (*orig_didCloseExpanded)(id, SEL, id, id);
static void (*orig_collectionWillCloseExpanded)(id, SEL, id, id);
static void (*orig_containerPresWillBegin)(id, SEL);
static void (*orig_detailPresWillBegin)(id, SEL);
static void (*orig_containerPresDismissWillBegin)(id, SEL);
static BOOL gCCFixDismissBypassHooked = NO;

/* ---- Utility helpers ---- */

static void ccfix_findCCAsterImage(void) {
    if (gCCFixCCAsterBase) return;
    uint32_t count = _dyld_image_count();
    for (uint32_t i = 0; i < count; i++) {
        const char *name = _dyld_get_image_name(i);
        if (name && strstr(name, "CCAster.dylib") != NULL) {
            uintptr_t slide = (uintptr_t)_dyld_get_image_vmaddr_slide(i);
            const struct mach_header *hdr = _dyld_get_image_header(i);
            uintptr_t base = (uintptr_t)hdr;
            if (base && slide) {
                gCCFixCCAsterBase = base;
                /* Verify exact expected CCAster binary instructions before touching private offsets */
                uint32_t i1 = *(const uint32_t *)(base + 0x24c04);
                uint32_t i2 = *(const uint32_t *)(base + 0x3e5e8);
                uint32_t i3 = *(const uint32_t *)(base + 0x5b47c);
                uint32_t i4 = *(const uint32_t *)(base + 0x5a598);
                gCCFixCCAsterVerified = (i1 == 0xd65f03c0u && i2 == 0x394a2908u &&
                                         i3 == 0x394c8508u && i4 == 0xf9428108u);
            }
            break;
        }
    }
}

static BOOL ccfix_isEditingNow(void) {
    ccfix_findCCAsterImage();
    if (gCCFixCCAsterVerified) {
        return (*(const uint8_t *)(gCCFixCCAsterBase + 0xa3262) != 0);
    }
    return gCCFixIsEditing;
}

static BOOL ccfix_isGestureLive(UIGestureRecognizer *gr) {
    if (!gr || !gr.enabled || !gr.view || !gr.view.window) return NO;
    UIGestureRecognizerState st = gr.state;
    return (st == UIGestureRecognizerStateBegan || st == UIGestureRecognizerStateChanged);
}

static void ccfix_healCCAsterStuckFlags(BOOL clearExpanded) {
    ccfix_findCCAsterImage();
    if (!gCCFixCCAsterVerified) return;
    /*
     * CCAster global transient gesture/modal latches verified against CCAster.dylib:
     *   0xa3260 = isDraggingModule        (checked by shouldReceiveTouch / ShouldBegin)
     *   0xa3263 = isExpandedModule        (checked by shouldReceiveTouch / ShouldBegin)
     *   0xa3288 = isPagePanning           (checked by modulePanned:)
     *   0xa3289 = isResizingModule        (checked by shouldReceiveTouch / ShouldBegin)
     *   0xa328a = isPageAnimating         (checked by modulePanned:)
     *   0xa328b = isExpandingOrDismissing (cleared on expand/dismiss completion)
     *   0xa32d9 = isPresentationPanning   (checked by modulePanned:)
     *   0xa3320 / 0xa3321 / 0xa3608 / 0xa3609 / 0xa3640 = connectivity modal latches
     */
    BOOL dragLive = ccfix_isGestureLive(gCCFixActiveModulePanGR);
    BOOL resizeLive = ccfix_isGestureLive(gCCFixActiveResizePanGR);
    if (!dragLive) gCCFixActiveModulePanGR = nil;
    if (!resizeLive) gCCFixActiveResizePanGR = nil;

    uint8_t *b = (uint8_t *)gCCFixCCAsterBase;
    if (!dragLive && b[0xa3260]) b[0xa3260] = 0;
    if (clearExpanded && b[0xa3263]) b[0xa3263] = 0;
    if (b[0xa3288]) b[0xa3288] = 0;
    if (!resizeLive && b[0xa3289]) b[0xa3289] = 0;
    if (b[0xa328a]) b[0xa328a] = 0;
    if (clearExpanded && b[0xa328b]) b[0xa328b] = 0;
    if (b[0xa32d9]) b[0xa32d9] = 0;
    if (clearExpanded) {
        if (b[0xa3320]) b[0xa3320] = 0;
        if (b[0xa3321]) b[0xa3321] = 0;
        if (b[0xa3608]) b[0xa3608] = 0;
        if (b[0xa3609]) b[0xa3609] = 0;
        if (b[0xa3640]) b[0xa3640] = 0;
    }
}

static NSString *ccfix_baseIdentifier(NSString *identifier);

static void ccfix_ensureBaseSizeInCCAster(NSString *identifier) {
    if (!identifier.length) return;
    ccfix_findCCAsterImage();
    if (!gCCFixCCAsterVerified) return;
    void *rawPtr = *(void *const *)(gCCFixCCAsterBase + 0xa3230);
    if (!rawPtr) return;
    id raw = (__bridge id)rawPtr;
    if (![raw isKindOfClass:[NSMutableDictionary class]]) return;
    NSMutableDictionary *baseSizes = (NSMutableDictionary *)raw;
    if (baseSizes[identifier]) return;

    NSString *base = ccfix_baseIdentifier(identifier);
    CCUILayoutSize sz = { 1, 1 };
    if ([base isEqualToString:kCCFixConnectivityID] || [base isEqualToString:kCCFixNowPlayingID]) {
        sz = (CCUILayoutSize){ 2, 2 };
    } else if ([base isEqualToString:kCCFixDisplayID] || [base isEqualToString:kCCFixAudioID]) {
        sz = (CCUILayoutSize){ 1, 2 };
    } else if ([base isEqualToString:@"com.apple.FocusUIModule"] || [base isEqualToString:@"com.apple.focus.private.dnd-ui"]) {
        sz = (CCUILayoutSize){ 2, 1 };
    }
    baseSizes[identifier] = [NSValue valueWithBytes:&sz objCType:@encode(CCUILayoutSize)];
}

static int ccfix_sysctl_get_int(const char *name, int fallback) {
    int v = fallback;
    size_t sz = sizeof(v);
    return (sysctlbyname(name, &v, &sz, NULL, 0) == 0) ? v : fallback;
}

static BOOL ccfix_sysctl_set_int(const char *name, int val) {
    return sysctlbyname(name, NULL, NULL, &val, sizeof(val)) == 0;
}

static void ccfix_haptic_light(void) {
    UIImpactFeedbackGenerator *gen = [[UIImpactFeedbackGenerator alloc] initWithStyle:UIImpactFeedbackStyleLight];
    [gen prepare];
    [gen impactOccurred];
}

static UIImage *ccfix_symbol(NSString *name, CGFloat ptSize, UIImageSymbolWeight weight) {
    UIImageSymbolConfiguration *cfg = [UIImageSymbolConfiguration configurationWithPointSize:ptSize weight:weight];
    UIImage *img = [UIImage systemImageNamed:name withConfiguration:cfg];
    if (!img) {
        img = [UIImage systemImageNamed:@"power" withConfiguration:cfg];
    }
    return img;
}

static NSString *ccfix_baseIdentifier(NSString *identifier) {
    if (!identifier.length) return nil;
    NSRange r = [identifier rangeOfString:@"#" options:NSBackwardsSearch];
    if (r.location != NSNotFound && r.location > 0) {
        return [identifier substringToIndex:r.location];
    }
    return identifier;
}

static inline CGRect ccfix_resizeHitRect(CGRect frame, BOOL small) {
    CGFloat inward = small ? 30.0 : 36.0;
    CGFloat outward = 10.0;
    return CGRectMake(CGRectGetMaxX(frame) - inward,
                      CGRectGetMaxY(frame) - inward,
                      inward + outward,
                      inward + outward);
}

static NSString *ccfix_moduleIdentifier(id obj) {
    if (!obj) return nil;
    if ([obj isKindOfClass:[NSString class]]) {
        return [(NSString *)obj length] > 0 ? (NSString *)obj : nil;
    }
    for (NSString *key in @[@"moduleIdentifier", @"_moduleIdentifier"]) {
        @try {
            id val = [obj valueForKey:key];
            if ([val isKindOfClass:[NSString class]] && [(NSString *)val length] > 0) {
                return (NSString *)val;
            }
        } @catch (__unused NSException *e) {}
    }
    @try {
        id ctx = [obj valueForKey:@"contentModuleContext"];
        id val = [ctx valueForKey:@"moduleIdentifier"];
        if ([val isKindOfClass:[NSString class]] && [(NSString *)val length] > 0) {
            return (NSString *)val;
        }
    } @catch (__unused NSException *e) {}
    @try {
        id mod = [obj valueForKey:@"module"];
        id ctx = [mod valueForKey:@"contentModuleContext"];
        id val = [ctx valueForKey:@"moduleIdentifier"];
        if ([val isKindOfClass:[NSString class]] && [(NSString *)val length] > 0) {
            return (NSString *)val;
        }
    } @catch (__unused NSException *e) {}
    @try {
        id meta = [obj valueForKey:@"metadata"];
        id val = [meta valueForKey:@"moduleIdentifier"];
        if ([val isKindOfClass:[NSString class]] && [(NSString *)val length] > 0) {
            return (NSString *)val;
        }
    } @catch (__unused NSException *e) {}
    return nil;
}

static BOOL ccfix_isModuleController(UIViewController *vc) {
    if (!vc) return NO;
    NSString *cls = NSStringFromClass(vc.class);
    return [cls containsString:@"ContentModuleContainerViewController"] ||
           [cls isEqualToString:@"CCAOwnedDuplicateModuleViewController"];
}

static NSArray<UIViewController *> *ccfix_collectModules(UIViewController *root) {
    if (!root) return @[];
    NSMutableArray<UIViewController *> *result = [NSMutableArray array];
    NSMutableArray<UIViewController *> *queue = [NSMutableArray arrayWithObject:root];
    while (queue.count > 0) {
        UIViewController *cur = queue.firstObject;
        [queue removeObjectAtIndex:0];
        if (ccfix_isModuleController(cur)) {
            [result addObject:cur];
        } else {
            [queue addObjectsFromArray:cur.childViewControllers];
        }
    }
    return result;
}

/* ---- Authentic iOS 18 Power Menu Overlay ("slide to reboot to Android") ---- */

static void ccfix_dismiss_control_center(void) {
    Class ccCls = objc_getClass("SBControlCenterController");
    SEL sh = sel_registerName("sharedInstanceIfExists");
    if (ccCls && [ccCls respondsToSelector:sh]) {
        id ctrl = ((id (*)(id, SEL))objc_msgSend)(ccCls, sh);
        SEL dis = sel_registerName("dismissAnimated:");
        if (ctrl && [ctrl respondsToSelector:dis]) {
            ((void (*)(id, SEL, BOOL))objc_msgSend)(ctrl, dis, YES);
        }
    }
}

static void ccfix_lock_screen(void) {
    ccfix_dismiss_control_center();
    Class lsCls = objc_getClass("SBLockScreenManager");
    SEL sh = sel_registerName("sharedInstanceIfExists");
    if (lsCls && [lsCls respondsToSelector:sh]) {
        id mgr = ((id (*)(id, SEL))objc_msgSend)(lsCls, sh);
        SEL lockSel = sel_registerName("lockUIFromSource:withOptions:");
        if (mgr && [mgr respondsToSelector:lockSel]) {
            ((void (*)(id, SEL, int, id))objc_msgSend)(mgr, lockSel, 1, nil);
        }
    }
}

static void ccfix_trigger_reboot_to_android(void (^statusUpdate)(NSString *text)) {
    dispatch_async(dispatch_get_global_queue(DISPATCH_QUEUE_PRIORITY_HIGH, 0), ^{
        if (statusUpdate) {
            dispatch_async(dispatch_get_main_queue(), ^{ statusUpdate(@"Saving /private/var..."); });
        }
        int state = ccfix_sysctl_get_int("kern.hakios.var_save", 0);
        if (state == 1 /* VAR_SAVE_IDLE */) {
            ccfix_sysctl_set_int("kern.hakios.var_save", 2 /* VAR_SAVE_WANTED */);
            for (int i = 0; i < 120; i++) {
                usleep(100000);
                int cur = ccfix_sysctl_get_int("kern.hakios.var_save", 0);
                if (cur == 3 /* VAR_SAVE_DONE */ || cur == 1) break;
            }
        }
        if (statusUpdate) {
            dispatch_async(dispatch_get_main_queue(), ^{ statusUpdate(@"Rebooting to Android..."); });
        }
        usleep(200000);
        dispatch_async(dispatch_get_main_queue(), ^{
            Class fbCls = objc_getClass("FBSystemService");
            SEL sh = sel_registerName("sharedInstance");
            if (fbCls && [fbCls respondsToSelector:sh]) {
                id svc = ((id (*)(id, SEL))objc_msgSend)(fbCls, sh);
                SEL sr = sel_registerName("shutdownAndReboot:forReason:");
                SEL sr2 = sel_registerName("shutdownAndReboot:");
                if (svc && [svc respondsToSelector:sr]) {
                    ((void (*)(id, SEL, BOOL, id))objc_msgSend)(svc, sr, YES, @"HakiosCCPowerMenu");
                    return;
                }
                if (svc && [svc respondsToSelector:sr2]) {
                    ((void (*)(id, SEL, BOOL))objc_msgSend)(svc, sr2, YES);
                    return;
                }
            }
            pid_t pid = 0;
            char *argv[] = { (char *)"/var/jb/usr/libexec/sileo/giveMeRoot", (char *)"/hakios/bin/toybox", (char *)"reboot", NULL };
            if (access(argv[0], X_OK) == 0) {
                (void)posix_spawn(&pid, argv[0], NULL, NULL, argv, environ);
            }
        });
    });
}

@interface HakiosCCPowerOverlayView : UIView
@property (nonatomic, copy) void (^onDismiss)(void);
@property (nonatomic, strong) UIVisualEffectView *blurView;
@property (nonatomic, strong) UIView *dimView;
@property (nonatomic, strong) UIView *trackView;
@property (nonatomic, strong) UIView *thumbView;
@property (nonatomic, strong) UILabel *slideLabel;
@property (nonatomic, strong) CAGradientLayer *shimmerMask;
@property (nonatomic, strong) UILabel *statusLabel;
@property (nonatomic, assign) BOOL sliding;
@property (nonatomic, assign) CGFloat slideTouchOffset;
@property (nonatomic, assign) BOOL triggered;
@end

@implementation HakiosCCPowerOverlayView

- (instancetype)initWithFrame:(CGRect)frame {
    self = [super initWithFrame:frame];
    if (self) {
        self.backgroundColor = [UIColor clearColor];

        /* Heavy dark Gaussian blur + deep scrim so background CC icons dissolve into soft color silhouettes */
        _blurView = [[UIVisualEffectView alloc] initWithEffect:[UIBlurEffect effectWithStyle:UIBlurEffectStyleDark]];
        [self addSubview:_blurView];

        _dimView = [[UIView alloc] init];
        _dimView.backgroundColor = [UIColor colorWithWhite:0.0 alpha:0.56];
        [self addSubview:_dimView];

        /* Sleek iOS pill track (74pt tall, 37pt radius, 5pt thumb inset) */
        _trackView = [[UIView alloc] init];
        _trackView.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.15];
        _trackView.layer.cornerRadius = 37.0;
        _trackView.layer.cornerCurve = kCACornerCurveContinuous;
        _trackView.layer.borderWidth = 0.5;
        _trackView.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.12].CGColor;
        [self addSubview:_trackView];

        _slideLabel = [[UILabel alloc] init];
        _slideLabel.text = @"slide to reboot to Android";
        _slideLabel.font = [UIFont systemFontOfSize:14.5 weight:UIFontWeightRegular];
        _slideLabel.textColor = [UIColor colorWithWhite:0.92 alpha:0.92];
        _slideLabel.textAlignment = NSTextAlignmentCenter;
        [_trackView addSubview:_slideLabel];

        /* Animated left-to-right shimmer / glint gradient mask matching Apple _UIGlintyStringView */
        _shimmerMask = [CAGradientLayer layer];
        _shimmerMask.colors = @[
            (id)[UIColor colorWithWhite:1.0 alpha:0.42].CGColor,
            (id)[UIColor colorWithWhite:1.0 alpha:0.42].CGColor,
            (id)[UIColor colorWithWhite:1.0 alpha:1.00].CGColor,
            (id)[UIColor colorWithWhite:1.0 alpha:0.42].CGColor,
            (id)[UIColor colorWithWhite:1.0 alpha:0.42].CGColor,
        ];
        _shimmerMask.locations = @[ @0.0, @0.30, @0.50, @0.70, @1.0 ];
        _shimmerMask.startPoint = CGPointMake(0.0, 0.5);
        _shimmerMask.endPoint = CGPointMake(1.0, 0.5);
        _slideLabel.layer.mask = _shimmerMask;

        CABasicAnimation *shimmer = [CABasicAnimation animationWithKeyPath:@"locations"];
        shimmer.fromValue = @[ @(-0.6), @(-0.35), @(-0.15), @(0.05), @(0.30) ];
        shimmer.toValue = @[ @(0.70), @(0.95), @(1.15), @(1.35), @(1.60) ];
        shimmer.duration = 2.2;
        shimmer.repeatCount = HUGE_VALF;
        shimmer.timingFunction = [CAMediaTimingFunction functionWithName:kCAMediaTimingFunctionEaseInEaseOut];
        [_shimmerMask addAnimation:shimmer forKey:@"ccfixShimmer"];

        /* White circular thumb (64x64pt, 5pt padding inside 74pt pill) */
        _trackView.userInteractionEnabled = NO;
        _thumbView = [[UIView alloc] init];
        _thumbView.userInteractionEnabled = NO;
        _thumbView.backgroundColor = [UIColor whiteColor];
        _thumbView.layer.cornerRadius = 32.0;
        UIImageView *pIcon = [[UIImageView alloc] initWithImage:ccfix_symbol(@"power", 26.0, UIImageSymbolWeightMedium)];
        pIcon.tintColor = [UIColor systemRedColor];
        pIcon.contentMode = UIViewContentModeScaleAspectFit;
        pIcon.frame = CGRectMake(18.0, 18.0, 28.0, 28.0);
        [_thumbView addSubview:pIcon];
        [_trackView addSubview:_thumbView];

        _statusLabel = [[UILabel alloc] init];
        _statusLabel.font = [UIFont systemFontOfSize:12.5 weight:UIFontWeightRegular];
        _statusLabel.textColor = [UIColor colorWithWhite:1.0 alpha:0.48];
        _statusLabel.textAlignment = NSTextAlignmentCenter;
        _statusLabel.text = @"Saves /private/var automatically";
        [self addSubview:_statusLabel];

        UIButton *respringBtn = [self makeActionButtonWithSymbol:@"arrow.clockwise" title:@"Respring" tint:[UIColor systemBlueColor] tag:401];
        [respringBtn addTarget:self action:@selector(onRespring) forControlEvents:UIControlEventTouchUpInside];
        [self addSubview:respringBtn];

        UIButton *lockBtn = [self makeActionButtonWithSymbol:@"lock.fill" title:@"Lock" tint:[UIColor systemOrangeColor] tag:402];
        [lockBtn addTarget:self action:@selector(onLock) forControlEvents:UIControlEventTouchUpInside];
        [self addSubview:lockBtn];

        /* Authentic iOS Cancel button: 56x56pt dark translucent circle + thin light-weight X */
        UIButton *cancelBtn = [UIButton buttonWithType:UIButtonTypeSystem];
        cancelBtn.tag = 403;
        cancelBtn.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.13];
        cancelBtn.layer.cornerRadius = 28.0;
        cancelBtn.layer.borderWidth = 0.5;
        cancelBtn.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.12].CGColor;
        [cancelBtn setImage:ccfix_symbol(@"xmark", 21.0, UIImageSymbolWeightLight) forState:UIControlStateNormal];
        cancelBtn.tintColor = [UIColor colorWithWhite:1.0 alpha:0.92];
        [cancelBtn addTarget:self action:@selector(onCancel) forControlEvents:UIControlEventTouchUpInside];
        [self addSubview:cancelBtn];

        UILabel *cancelLbl = [[UILabel alloc] init];
        cancelLbl.tag = 404;
        cancelLbl.text = @"Cancel";
        cancelLbl.font = [UIFont systemFontOfSize:13.0 weight:UIFontWeightRegular];
        cancelLbl.textColor = [UIColor colorWithWhite:1.0 alpha:0.86];
        cancelLbl.textAlignment = NSTextAlignmentCenter;
        [self addSubview:cancelLbl];
    }
    return self;
}

- (UIButton *)makeActionButtonWithSymbol:(NSString *)sym title:(NSString *)title tint:(UIColor *)tint tag:(NSInteger)tag {
    UIButton *b = [UIButton buttonWithType:UIButtonTypeSystem];
    b.tag = tag;
    b.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.12];
    b.layer.cornerRadius = 24.0;
    b.layer.cornerCurve = kCACornerCurveContinuous;
    b.layer.borderWidth = 0.5;
    b.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.12].CGColor;
    [b setImage:ccfix_symbol(sym, 16.0, UIImageSymbolWeightMedium) forState:UIControlStateNormal];
    [b setTitle:[NSString stringWithFormat:@"  %@", title] forState:UIControlStateNormal];
    b.tintColor = tint;
    [b setTitleColor:[UIColor colorWithWhite:1.0 alpha:0.92] forState:UIControlStateNormal];
    b.titleLabel.font = [UIFont systemFontOfSize:14.5 weight:UIFontWeightMedium];
    return b;
}

- (void)layoutSubviews {
    [super layoutSubviews];
    CGFloat w = self.bounds.size.width;
    CGFloat h = self.bounds.size.height;
    _blurView.frame = self.bounds;
    _dimView.frame = self.bounds;

    CGFloat trackW = MIN(296.0, w - 58.0);
    CGFloat trackH = 74.0;
    CGFloat trackY = h * 0.21;
    _trackView.frame = CGRectMake((w - trackW) * 0.5, trackY, trackW, trackH);
    _slideLabel.frame = CGRectMake(72.0, 0, trackW - 84.0, trackH);
    _shimmerMask.frame = _slideLabel.bounds;
    if (!_triggered && !_sliding) {
        _thumbView.frame = CGRectMake(5.0, 5.0, 64.0, 64.0);
    }
    _statusLabel.frame = CGRectMake(24.0, CGRectGetMaxY(_trackView.frame) + 12.0, w - 48.0, 18.0);

    CGFloat btnW = (trackW - 14.0) * 0.5;
    CGFloat btnY = CGRectGetMaxY(_statusLabel.frame) + 32.0;
    [self viewWithTag:401].frame = CGRectMake((w - trackW) * 0.5, btnY, btnW, 48.0);
    [self viewWithTag:402].frame = CGRectMake((w - trackW) * 0.5 + btnW + 14.0, btnY, btnW, 48.0);

    [self viewWithTag:403].frame = CGRectMake((w - 56.0) * 0.5, h - 128.0, 56.0, 56.0);
    [self viewWithTag:404].frame = CGRectMake((w - 100.0) * 0.5, h - 66.0, 100.0, 18.0);
}

- (BOOL)gestureRecognizerShouldBegin:(UIGestureRecognizer *)gestureRecognizer {
    /* Prevent any external Control Center / CCAster gesture recognizer from stealing touches */
    return (gestureRecognizer.view == self);
}

- (void)touchesBegan:(NSSet<UITouch *> *)touches withEvent:(UIEvent *)event {
    [super touchesBegan:touches withEvent:event];
    if (_triggered) return;
    UITouch *touch = touches.anyObject;
    if (!touch) return;
    CGPoint pt = [touch locationInView:_trackView];
    CGRect hitRect = CGRectInset(_thumbView.frame, -20.0, -20.0);
    if (CGRectContainsPoint(hitRect, pt)) {
        _sliding = YES;
        _slideTouchOffset = pt.x - CGRectGetMinX(_thumbView.frame);
        ccfix_haptic_light();
    }
}

- (void)touchesMoved:(NSSet<UITouch *> *)touches withEvent:(UIEvent *)event {
    [super touchesMoved:touches withEvent:event];
    if (!_sliding || _triggered) return;
    UITouch *touch = touches.anyObject;
    if (!touch) return;
    CGFloat maxX = _trackView.bounds.size.width - 64.0 - 5.0;
    CGPoint pt = [touch locationInView:_trackView];
    CGFloat nx = pt.x - _slideTouchOffset;
    if (nx < 5.0) nx = 5.0;
    if (nx > maxX) nx = maxX;
    _thumbView.frame = CGRectMake(nx, 5.0, 64.0, 64.0);
    CGFloat prog = (nx - 5.0) / MAX(1.0, maxX - 5.0);
    _slideLabel.alpha = MAX(0.0, 1.0 - prog * 1.6);
}

- (void)finishSlide {
    if (!_sliding || _triggered) return;
    _sliding = NO;
    CGFloat maxX = _trackView.bounds.size.width - 64.0 - 5.0;
    CGFloat curX = CGRectGetMinX(_thumbView.frame);
    CGFloat prog = (curX - 5.0) / MAX(1.0, maxX - 5.0);
    if (prog >= 0.78) {
        _triggered = YES;
        ccfix_haptic_light();
        [UIView animateWithDuration:0.15 animations:^{
            self.thumbView.frame = CGRectMake(maxX, 5.0, 64.0, 64.0);
            self.slideLabel.alpha = 0.0;
        }];
        __weak typeof(self) ws = self;
        ccfix_trigger_reboot_to_android(^(NSString *txt) {
            ws.statusLabel.text = txt;
            ws.statusLabel.textColor = [UIColor colorWithWhite:1.0 alpha:0.85];
        });
    } else {
        [UIView animateWithDuration:0.25 delay:0 usingSpringWithDamping:0.8 initialSpringVelocity:0 options:0 animations:^{
            self.thumbView.frame = CGRectMake(5.0, 5.0, 64.0, 64.0);
            self.slideLabel.alpha = 1.0;
        } completion:nil];
    }
}

- (void)touchesEnded:(NSSet<UITouch *> *)touches withEvent:(UIEvent *)event {
    [super touchesEnded:touches withEvent:event];
    [self finishSlide];
}

- (void)touchesCancelled:(NSSet<UITouch *> *)touches withEvent:(UIEvent *)event {
    [super touchesCancelled:touches withEvent:event];
    [self finishSlide];
}

- (void)onRespring {
    ccfix_haptic_light();
    _statusLabel.text = @"Respringing SpringBoard...";
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.15 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
        exit(0);
    });
}

- (void)onLock {
    ccfix_haptic_light();
    if (self.onDismiss) self.onDismiss();
    ccfix_lock_screen();
}

- (void)onCancel {
    ccfix_haptic_light();
    if (self.onDismiss) self.onDismiss();
}

@end

static void ccfix_presentPowerMenu(UIViewController *overlay, UIView *triggerView) {
    if (gCCFixPowerOverlay || gCCFixPowerWindow) return;
    UIWindow *srcWin = triggerView.window ?: overlay.view.window;
    UIView *host = nil;
    UIWindow *powerWin = nil;

    if (srcWin && srcWin.windowScene) {
        powerWin = [[UIWindow alloc] initWithWindowScene:srcWin.windowScene];
    } else {
        powerWin = [[UIWindow alloc] initWithFrame:UIScreen.mainScreen.bounds];
    }
    if (powerWin) {
        powerWin.windowLevel = MAX((srcWin ? srcWin.windowLevel + 10.0 : 0.0), UIWindowLevelAlert + 500.0);
        powerWin.backgroundColor = [UIColor clearColor];
        UIViewController *rootVC = [[UIViewController alloc] init];
        rootVC.view.backgroundColor = [UIColor clearColor];
        powerWin.rootViewController = rootVC;
        powerWin.hidden = NO;
        gCCFixPowerWindow = powerWin;
        host = rootVC.view;
    } else {
        host = srcWin ?: overlay.view;
    }
    if (!host) return;

    HakiosCCPowerOverlayView *powerView = [[HakiosCCPowerOverlayView alloc] initWithFrame:host.bounds];
    powerView.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    powerView.layer.zPosition = 9999.0;
    powerView.alpha = 0.0;
    __weak HakiosCCPowerOverlayView *weakPower = powerView;
    powerView.onDismiss = ^{
        HakiosCCPowerOverlayView *pv = weakPower;
        gCCFixPowerOverlay = nil;
        if (!pv) {
            gCCFixPowerWindow.hidden = YES;
            gCCFixPowerWindow = nil;
            return;
        }
        pv.userInteractionEnabled = NO;
        [UIView animateWithDuration:0.20 animations:^{
            pv.alpha = 0.0;
        } completion:^(__unused BOOL finished) {
            [pv removeFromSuperview];
            gCCFixPowerWindow.hidden = YES;
            gCCFixPowerWindow = nil;
        }];
    };

    [host addSubview:powerView];
    [host bringSubviewToFront:powerView];
    gCCFixPowerOverlay = powerView;
    ccfix_haptic_light();
    [UIView animateWithDuration:0.22 animations:^{
        powerView.alpha = 1.0;
    }];
}

static void ccfix_bouncePowerButton(UIView *btn) {
    if (!btn) return;
    [UIView animateWithDuration:0.10 animations:^{
        btn.transform = CGAffineTransformMakeScale(0.86, 0.86);
    } completion:^(__unused BOOL f) {
        [UIView animateWithDuration:0.16 animations:^{
            btn.transform = CGAffineTransformIdentity;
        }];
    }];
}

static void ccfix_tunePowerButtonInOverlay(UIViewController *overlay) {
    if (!overlay.view) return;
    UIView *btn = [overlay.view viewWithTag:kCCFixPowerButtonTag];
    if (!btn && overlay.view.window) {
        btn = [overlay.view.window viewWithTag:kCCFixPowerButtonTag];
    }
    if (!btn) return;
    btn.userInteractionEnabled = YES;
    for (UIGestureRecognizer *gr in btn.gestureRecognizers) {
        if ([gr isKindOfClass:[UILongPressGestureRecognizer class]]) {
            ((UILongPressGestureRecognizer *)gr).minimumPressDuration = 0.35;
        }
    }
}

static void hook_ignoreTap(id self, SEL _cmd, id sender) {
    if ([sender isKindOfClass:[UIView class]] && [(UIView *)sender tag] == kCCFixPowerButtonTag) {
        UIView *btn = (UIView *)sender;
        ccfix_bouncePowerButton(btn);
        ccfix_presentPowerMenu(gCCFixOverlay, btn);
        return;
    }
    if (orig_ignoreTap) {
        orig_ignoreTap(self, _cmd, sender);
    }
}

static void hook_powerHeld(id self, SEL _cmd, UIGestureRecognizer *gesture) {
    (void)self;
    (void)_cmd;
    if (!gesture) return;
    if (gesture.state == UIGestureRecognizerStateBegan) {
        UIView *btn = gesture.view;
        ccfix_bouncePowerButton(btn);
        ccfix_presentPowerMenu(gCCFixOverlay, btn);
    }
}

/* ---- Removable fixed modules (Connectivity, Media, Focus, Sliders, etc.) ---- */

static void ccfix_loadHiddenFixedModules(void) {
    if (gCCFixHiddenFixed) return;
    gCCFixHiddenFixed = [NSMutableSet set];
    gCCFixStockFixedIds = [NSMutableSet setWithObjects:
        kCCFixConnectivityID,
        kCCFixNowPlayingID,
        kCCFixDisplayID,
        kCCFixAudioID,
        @"com.apple.control-center.OrientationLockModule",
        @"com.apple.mediaremote.controlcenter.airplaymirroring",
        @"com.apple.focus.private.dnd-ui",
        nil];
    CFPreferencesAppSynchronize(kCCFixPrefsDomain);
    CFPropertyListRef val = CFPreferencesCopyAppValue(kCCFixHiddenFixedKey, kCCFixPrefsDomain);
    if (val && CFGetTypeID(val) == CFArrayGetTypeID()) {
        for (id item in (__bridge NSArray *)val) {
            if ([item isKindOfClass:[NSString class]] && [(NSString *)item length] > 0) {
                [gCCFixHiddenFixed addObject:item];
            }
        }
    }
    if (val) CFRelease(val);
}

static void ccfix_saveHiddenFixedModules(void) {
    ccfix_loadHiddenFixedModules();
    NSArray<NSString *> *arr = [[gCCFixHiddenFixed allObjects] sortedArrayUsingSelector:@selector(compare:)];
    CFPreferencesSetAppValue(kCCFixHiddenFixedKey, (__bridge CFArrayRef)arr, kCCFixPrefsDomain);
    CFPreferencesAppSynchronize(kCCFixPrefsDomain);
}

static void ccfix_notifyModuleSettingsChanged(void) {
    Class provCls = NSClassFromString(@"CCSModuleSettingsProvider");
    SEL sharedProvSel = NSSelectorFromString(@"sharedProvider");
    SEL notifySel = NSSelectorFromString(@"orderedEnabledModuleIdentifiersChangedForSettingsProvider:");
    id prov = (provCls && [provCls respondsToSelector:sharedProvSel])
                  ? ((id (*)(id, SEL))objc_msgSend)(provCls, sharedProvSel)
                  : nil;
    if (!prov) return;

    NSMutableSet *notified = [NSMutableSet set];
    @try {
        id obsObj = [prov valueForKey:@"_observers"];
        NSArray *obsList = nil;
        if ([obsObj respondsToSelector:@selector(allObjects)]) {
            obsList = [obsObj allObjects];
        } else if ([obsObj isKindOfClass:[NSArray class]]) {
            obsList = (NSArray *)obsObj;
        }
        for (id obs in obsList) {
            if (!obs || [notified containsObject:obs]) continue;
            if ([obs respondsToSelector:notifySel]) {
                [notified addObject:obs];
                ((void (*)(id, SEL, id))objc_msgSend)(obs, notifySel, prov);
            }
        }
    } @catch (__unused NSException *e) {}

    Class mgrCls = NSClassFromString(@"CCUIModuleInstanceManager");
    SEL sharedMgrSel = NSSelectorFromString(@"sharedInstance");
    id mgr = (mgrCls && [mgrCls respondsToSelector:sharedMgrSel])
                 ? ((id (*)(id, SEL))objc_msgSend)(mgrCls, sharedMgrSel)
                 : nil;
    if (mgr && ![notified containsObject:mgr] && [mgr respondsToSelector:notifySel]) {
        ((void (*)(id, SEL, id))objc_msgSend)(mgr, notifySel, prov);
    }
    /* Also push updated enabled set directly to CCUIModuleInstanceManager so fixed removals apply immediately */
    if (mgr) {
        @try {
            NSSet *curEnabled = [mgr valueForKey:@"_enabledModuleIdentifiers"];
            if ([curEnabled isKindOfClass:[NSSet class]]) {
                NSMutableSet *updated = [curEnabled mutableCopy];
                for (NSString *hid in gCCFixHiddenFixed) {
                    [updated removeObject:hid];
                }
                SEL fixedSel = NSSelectorFromString(@"orderedFixedModuleIdentifiers");
                if ([prov respondsToSelector:fixedSel]) {
                    NSArray *fixedNow = ((NSArray *(*)(id, SEL))objc_msgSend)(prov, fixedSel);
                    if ([fixedNow isKindOfClass:[NSArray class]]) {
                        [updated addObjectsFromArray:fixedNow];
                    }
                }
                SEL setEnabledSel = NSSelectorFromString(@"setEnabledModuleIdentifiers:");
                if ([mgr respondsToSelector:setEnabledSel] && ![updated isEqualToSet:curEnabled]) {
                    ((void (*)(id, SEL, id))objc_msgSend)(mgr, setEnabledSel, [updated copy]);
                }
            }
        } @catch (__unused NSException *e) {}
    }
}

static NSArray<NSString *> *ccfix_filterFixedArray(NSArray<NSString *> *orig) {
    ccfix_loadHiddenFixedModules();
    if (orig.count > 0) {
        [gCCFixStockFixedIds addObjectsFromArray:orig];
    }
    if (gCCFixHiddenFixed.count == 0) return orig;
    NSMutableArray<NSString *> *filtered = [NSMutableArray arrayWithCapacity:orig.count];
    for (NSString *mid in orig) {
        if (![gCCFixHiddenFixed containsObject:mid]) {
            [filtered addObject:mid];
        }
    }
    return filtered;
}

static NSArray<NSString *> *hook_orderedFixedIds(id self, SEL _cmd) {
    NSArray<NSString *> *orig = orig_orderedFixedIds ? orig_orderedFixedIds(self, _cmd) : @[];
    return ccfix_filterFixedArray(orig);
}

static NSArray<NSString *> *hook_orderedUserEnabledFixedIds(id self, SEL _cmd) {
    NSArray<NSString *> *orig = orig_orderedUserEnabledFixedIds ? orig_orderedUserEnabledFixedIds(self, _cmd) : @[];
    return ccfix_filterFixedArray(orig);
}

static UIButton *ccfix_findRemoveButtonAtPoint(CGPoint pt, UIViewController *overlay) {
    if (!overlay.view) return nil;
    CGRect bounds = overlay.view.bounds;
    NSMutableArray<UIButton *> *candidates = [NSMutableArray array];
    for (UIViewController *mod in ccfix_collectModules(overlay)) {
        UIView *mv = mod.view;
        if (!mv || mv.hidden || mv.alpha <= 0.01 || mv.layer.opacity <= 0.01f) continue;
        CGRect mf = [mv convertRect:mv.bounds toView:overlay.view];
        if (!CGRectIntersectsRect(CGRectInset(mf, -32.0, -32.0), bounds)) continue;
        UIView *host = mv.superview;
        if (host) {
            for (UIView *sub in host.subviews) {
                if (sub.tag == kCCFixRemoveButtonTag && [sub isKindOfClass:[UIButton class]] &&
                    !sub.hidden && sub.alpha > 0.01) {
                    [candidates addObject:(UIButton *)sub];
                }
            }
        }
        for (UIView *sub in mv.subviews) {
            if (sub.tag == kCCFixRemoveButtonTag && [sub isKindOfClass:[UIButton class]] &&
                !sub.hidden && sub.alpha > 0.01) {
                [candidates addObject:(UIButton *)sub];
            }
        }
    }
    for (UIView *sub in overlay.view.subviews) {
        if (sub.tag == kCCFixRemoveButtonTag && [sub isKindOfClass:[UIButton class]] &&
            !sub.hidden && sub.alpha > 0.01) {
            [candidates addObject:(UIButton *)sub];
        }
    }
    for (UIButton *btn in candidates) {
        if (!btn.superview) continue;
        CGRect rf = [btn.superview convertRect:btn.frame toView:overlay.view];
        if (CGRectContainsPoint(CGRectInset(rf, -18.0, -18.0), pt)) {
            btn.userInteractionEnabled = YES;
            return btn;
        }
    }
    return nil;
}

static UIButton *hook_removeButtonAtPoint(id self, SEL _cmd, CGPoint pt, UIViewController *overlay) {
    UIButton *btn = orig_removeButtonAtPoint ? orig_removeButtonAtPoint(self, _cmd, pt, overlay) : nil;
    if (btn) return btn;
    return ccfix_findRemoveButtonAtPoint(pt, overlay ?: gCCFixOverlay);
}

static void ccfix_resyncEditChrome(id coordinator);

static void hook_removeTapped(id self, SEL _cmd, UIButton *sender) {
    ccfix_loadHiddenFixedModules();
    NSString *identifier = nil;
    if (sender) {
        id assoc = objc_getAssociatedObject(sender, @selector(removeTapped:));
        if ([assoc isKindOfClass:[NSString class]]) {
            identifier = (NSString *)assoc;
        }
    }
    if (!identifier.length && sender && sender.superview && gCCFixOverlay.view) {
        CGPoint btnCenter = [sender.superview convertPoint:sender.center toView:gCCFixOverlay.view];
        CGFloat bestDist = 48.0;
        for (UIViewController *mod in ccfix_collectModules(gCCFixOverlay)) {
            if (!mod.isViewLoaded || !mod.view || mod.view.hidden || mod.view.alpha <= 0.01) continue;
            CGRect mf = [mod.view convertRect:mod.view.bounds toView:gCCFixOverlay.view];
            CGFloat dx = btnCenter.x - CGRectGetMinX(mf);
            CGFloat dy = btnCenter.y - CGRectGetMinY(mf);
            CGFloat dist = hypot(dx, dy);
            if (dist < bestDist) {
                NSString *mid = ccfix_moduleIdentifier(mod);
                if (mid.length) {
                    bestDist = dist;
                    identifier = mid;
                }
            }
        }
    }
    BOOL isFixed = (identifier.length > 0 && [gCCFixStockFixedIds containsObject:identifier]);
    if (isFixed) {
        [gCCFixHiddenFixed addObject:identifier];
        ccfix_saveHiddenFixedModules();
    }
    if (orig_removeTapped) {
        orig_removeTapped(self, _cmd, sender);
    }
    if (isFixed) {
        __weak id weakSelf = self;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.26 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
            ccfix_notifyModuleSettingsChanged();
            ccfix_resyncEditChrome(weakSelf);
        });
    }
}

static void ccfix_resyncEditChrome(id coordinator) {
    UIViewController *ov = gCCFixOverlay;
    if (!coordinator || !ov) return;
    if (ov.isViewLoaded && ov.view) {
        [ov.view setNeedsLayout];
        [ov.view layoutIfNeeded];
    }
    SEL resettleSel = NSSelectorFromString(@"resettleAfterCollectionRebuild");
    if ([coordinator respondsToSelector:resettleSel]) {
        ((void (*)(id, SEL))objc_msgSend)(coordinator, resettleSel);
    }
    if (gCCFixIsEditing) {
        SEL applyModSel = NSSelectorFromString(@"applyEditingToModule:editing:");
        if ([coordinator respondsToSelector:applyModSel]) {
            for (UIViewController *mod in ccfix_collectModules(ov)) {
                ((void (*)(id, SEL, id, BOOL))objc_msgSend)(coordinator, applyModSel, mod, YES);
            }
        }
        SEL setPresSel = NSSelectorFromString(@"setEditPresentation:forOverlay:animated:");
        if ([coordinator respondsToSelector:setPresSel]) {
            ((void (*)(id, SEL, BOOL, id, BOOL))objc_msgSend)(coordinator, setPresSel, YES, ov, NO);
        }
    }
}

static void hook_addModuleToCC(id self, SEL _cmd, NSString *identifier) {
    ccfix_loadHiddenFixedModules();
    if (identifier.length > 0 && [gCCFixHiddenFixed containsObject:identifier]) {
        [gCCFixHiddenFixed removeObject:identifier];
        ccfix_saveHiddenFixedModules();
        ccfix_ensureBaseSizeInCCAster(identifier);
        ccfix_notifyModuleSettingsChanged();
        __weak id weakSelf = self;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.16 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
            ccfix_ensureBaseSizeInCCAster(identifier);
            ccfix_resyncEditChrome(weakSelf);
        });
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.48 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
            ccfix_ensureBaseSizeInCCAster(identifier);
            ccfix_resyncEditChrome(weakSelf);
        });
        return;
    }
    if (orig_addModuleToCC) {
        orig_addModuleToCC(self, _cmd, identifier);
    }
}

/* ---- Slider edit-mode interaction helpers ---- */

static void ccfix_disableGestureForEditing(UIGestureRecognizer *gr) {
    if (!gr || !gr.enabled) return;
    if (!gCCFixDisabledEditGestures) {
        gCCFixDisabledEditGestures = [NSHashTable weakObjectsHashTable];
    }
    gr.enabled = NO;
    [gCCFixDisabledEditGestures addObject:gr];
}

static void ccfix_restoreDisabledEditGestures(void) {
    if (!gCCFixDisabledEditGestures) return;
    for (UIGestureRecognizer *gr in [gCCFixDisabledEditGestures allObjects]) {
        gr.enabled = YES;
    }
    [gCCFixDisabledEditGestures removeAllObjects];
}

static void ccfix_setSlidersInteractive(UIView *root, BOOL enabled, NSUInteger depth) {
    if (!root || depth > 10) return;
    if (root.tag == kCCFixRemoveButtonTag || root.tag == kCCFixResizeButtonTag ||
        root.tag == kCCFixEditBlockerTag) {
        return;
    }
    NSString *cls = NSStringFromClass(root.class);
    if ([cls containsString:@"CCAExpanded"] || [cls containsString:@"CCAEdit"] ||
        [cls containsString:@"BackgroundView"]) {
        return;
    }
    BOOL isSlider = ([cls containsString:@"Slider"] || [root isKindOfClass:[UISlider class]]);
    if (isSlider) {
        root.userInteractionEnabled = enabled;
        if (!enabled) {
            for (UIGestureRecognizer *gr in root.gestureRecognizers) {
                NSString *delCls = gr.delegate ? NSStringFromClass([gr.delegate class]) : @"";
                if ([delCls containsString:@"CCAster"]) continue;
                ccfix_disableGestureForEditing(gr);
            }
        }
    }
    for (UIView *sub in root.subviews) {
        ccfix_setSlidersInteractive(sub, enabled, depth + 1);
    }
}

static void ccfix_setModuleEditBlockersHidden(UIView *root, BOOL hidden, NSUInteger depth) {
    if (!root || depth > 5) return;
    if (root.tag == kCCFixEditBlockerTag) {
        root.hidden = hidden;
        root.userInteractionEnabled = !hidden;
        return;
    }
    for (UIView *sub in root.subviews) {
        ccfix_setModuleEditBlockersHidden(sub, hidden, depth + 1);
    }
}

static void ccfix_hideAllModuleEditBlockers(UIViewController *root) {
    if (!root) return;
    for (UIViewController *mod in ccfix_collectModules(root)) {
        if (mod.isViewLoaded && mod.view) {
            ccfix_setModuleEditBlockersHidden(mod.view, YES, 0);
        }
    }
    if (root.presentedViewController && root.presentedViewController.isViewLoaded) {
        ccfix_setModuleEditBlockersHidden(root.presentedViewController.view, YES, 0);
    }
}

static void ccfix_syncEditShield(UIViewController *overlay, BOOL editing) {
    if (!overlay || !overlay.isViewLoaded || !overlay.view) return;
    UIView *shield = [overlay.view viewWithTag:kCCFixEditShieldTag];
    if (!shield) return;
    if (editing) {
        /*
         * CCAster sets shield.userInteractionEnabled = NO when edit presentation animates
         * back to 0 (0x4c1a8), but setEditPresentation:YES (0x49d48..0x49da0) only sets
         * hidden = NO and forgets to re-enable userInteractionEnabled! Without this, every
         * subsequent Edit Mode session lets touches fall through to CCUIScrollView where
         * CCUIDismissalGestureRecognizer hijacks tile drags and cancels them.
         */
        shield.frame = overlay.view.bounds;
        shield.hidden = NO;
        shield.alpha = 1.0;
        shield.userInteractionEnabled = YES;
    } else {
        shield.hidden = YES;
        shield.userInteractionEnabled = NO;
    }
}

static void ccfix_collectAndDisableDismissalGRs(UIView *view, NSUInteger depth) {
    if (!view || depth > 5) return;
    for (UIGestureRecognizer *gr in view.gestureRecognizers) {
        if (!gr.enabled) continue;
        NSString *gcls = NSStringFromClass(gr.class);
        if ([gcls containsString:@"DismissalGestureRecognizer"]) {
            if (!gCCFixDisabledDismissGestures) {
                gCCFixDisabledDismissGestures = [NSHashTable weakObjectsHashTable];
            }
            gr.enabled = NO;
            [gCCFixDisabledDismissGestures addObject:gr];
        }
    }
    for (UIView *sub in view.subviews) {
        ccfix_collectAndDisableDismissalGRs(sub, depth + 1);
    }
}

static void ccfix_setDismissalGesturesEnabled(UIViewController *overlay, BOOL enabled) {
    if (enabled) {
        if (gCCFixDisabledDismissGestures) {
            for (UIGestureRecognizer *gr in [gCCFixDisabledDismissGestures allObjects]) {
                gr.enabled = YES;
            }
            [gCCFixDisabledDismissGestures removeAllObjects];
        }
        return;
    }
    if (!overlay || !overlay.isViewLoaded || !overlay.view) return;
    ccfix_collectAndDisableDismissalGRs(overlay.view, 0);
    UIView *anc = overlay.view.superview;
    for (NSUInteger d = 0; anc && d < 4; d++, anc = anc.superview) {
        for (UIGestureRecognizer *gr in anc.gestureRecognizers) {
            if (!gr.enabled) continue;
            if ([NSStringFromClass(gr.class) containsString:@"DismissalGestureRecognizer"]) {
                if (!gCCFixDisabledDismissGestures) {
                    gCCFixDisabledDismissGestures = [NSHashTable weakObjectsHashTable];
                }
                gr.enabled = NO;
                [gCCFixDisabledDismissGestures addObject:gr];
            }
        }
    }
}

static void ccfix_syncAllSlidersForEditing(UIViewController *overlay, BOOL editing) {
    if (!editing) {
        ccfix_restoreDisabledEditGestures();
    }
    if (!overlay) return;
    for (UIViewController *mod in ccfix_collectModules(overlay)) {
        NSString *base = ccfix_baseIdentifier(ccfix_moduleIdentifier(mod));
        if ([base isEqualToString:kCCFixDisplayID] || [base isEqualToString:kCCFixAudioID]) {
            ccfix_setSlidersInteractive(mod.view, !editing, 0);
        }
    }
}

static BOOL ccfix_pointIsInsideSliderModule(CGPoint ptInOverlay, UIViewController *overlay) {
    if (!overlay.view) return NO;
    for (UIViewController *mod in ccfix_collectModules(overlay)) {
        NSString *base = ccfix_baseIdentifier(ccfix_moduleIdentifier(mod));
        if (![base isEqualToString:kCCFixDisplayID] && ![base isEqualToString:kCCFixAudioID]) continue;
        UIView *mv = mod.isViewLoaded ? mod.view : nil;
        if (!mv || mv.hidden || mv.alpha <= 0.01) continue;
        CGRect mf = [mv convertRect:mv.bounds toView:overlay.view];
        if (CGRectContainsPoint(mf, ptInOverlay)) {
            return YES;
        }
    }
    return NO;
}

static BOOL ccfix_viewIsInsideSliderModule(UIView *v) {
    NSUInteger depth = 0;
    while (v && depth < 14) {
        NSString *cls = NSStringFromClass(v.class);
        if ([cls containsString:@"Slider"] || [cls containsString:@"DisplayModule"] ||
            [cls containsString:@"AudioModule"]) {
            return YES;
        }
        v = v.superview;
        depth++;
    }
    return NO;
}

/* ---- Resize hitbox & drag proxy helpers ---- */

static UIButton *ccfix_resizeButtonForOverlayPoint(CGPoint overlayPoint, UIViewController *overlay) {
    if (!overlay.view) return nil;
    CGRect bounds = overlay.view.bounds;
    NSArray<UIViewController *> *modules = ccfix_collectModules(overlay);
    for (UIViewController *mod in modules) {
        UIView *mv = mod.view;
        if (!mv || mv.hidden || mv.alpha <= 0.01 || mv.layer.opacity <= 0.01f) continue;
        CGRect modFrame = [mv convertRect:mv.bounds toView:overlay.view];
        if (!CGRectIntersectsRect(CGRectInset(modFrame, -24.0, -24.0), bounds)) continue;
        BOOL small = MIN(CGRectGetWidth(mv.bounds), CGRectGetHeight(mv.bounds)) < 100.0;
        UIView *host = mv.superview;
        if (host) {
            for (UIView *sub in host.subviews) {
                if (sub.tag != kCCFixResizeButtonTag || ![sub isKindOfClass:[UIButton class]]) continue;
                if (sub.hidden || sub.alpha <= 0.01 || !sub.userInteractionEnabled) continue;
                CGRect rf = [host convertRect:sub.frame toView:overlay.view];
                if (CGRectContainsPoint(ccfix_resizeHitRect(rf, small), overlayPoint)) {
                    return (UIButton *)sub;
                }
            }
        }
    }
    for (UIView *sub in overlay.view.subviews) {
        if (sub.tag != kCCFixResizeButtonTag || ![sub isKindOfClass:[UIButton class]]) continue;
        if (sub.hidden || sub.alpha <= 0.01 || !sub.userInteractionEnabled) continue;
        if (CGRectContainsPoint(ccfix_resizeHitRect(sub.frame, YES), overlayPoint)) {
            return (UIButton *)sub;
        }
    }
    return nil;
}

static void ccfix_stripBlurEffectsInProxy(UIView *view, NSUInteger depth) {
    if (!view || depth > 4) return;
    if ([view isKindOfClass:[UIVisualEffectView class]]) {
        UIVisualEffectView *vev = (UIVisualEffectView *)view;
        vev.effect = nil;
        if (vev.layer.mask != nil) {
            vev.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.62];
        } else if (CGRectGetWidth(vev.bounds) <= 32.0 && CGRectGetHeight(vev.bounds) <= 32.0) {
            vev.backgroundColor = [UIColor colorWithWhite:0.90 alpha:0.90];
        } else {
            vev.backgroundColor = [UIColor colorWithWhite:0.14 alpha:0.62];
        }
    }
    for (UIView *sub in view.subviews) {
        ccfix_stripBlurEffectsInProxy(sub, depth + 1);
    }
}

/* ---- Expanded Media Player 4x6 & 4x7 layout ---- */

static BOOL ccfix_isTallMediaCard(UIView *view) {
    if (gCCFixNowPlayingModalExpanded) return NO;
    UIView *v = view;
    UIView *mruView = nil;
    BOOL inGridCollection = NO;
    NSUInteger depth = 0;
    while (v && depth < 18) {
        NSString *cls = NSStringFromClass(v.class);
        if (!mruView && [cls isEqualToString:@"MRUNowPlayingView"]) {
            mruView = v;
        }
        if ([cls containsString:@"TransitionView"] || [cls containsString:@"Presentation"]) {
            return NO;
        }
        if ([cls isEqualToString:@"MRUControlCenterView"]) {
            @try {
                id st = [v valueForKey:@"state"];
                if ([st respondsToSelector:@selector(integerValue)] && [st integerValue] != 0) {
                    return NO;
                }
            } @catch (__unused NSException *e) {}
        }
        if ([cls isEqualToString:@"CCUIModuleCollectionView"]) {
            inGridCollection = YES;
        }
        v = v.superview;
        depth++;
    }
    if (!mruView || !inGridCollection) return NO;

    UIResponder *resp = mruView.nextResponder;
    NSUInteger rdepth = 0;
    while (resp && rdepth < 14) {
        NSString *rcls = NSStringFromClass(resp.class);
        if ([rcls containsString:@"ContentModuleContainerViewController"]) {
            @try {
                id exp = [resp valueForKey:@"expanded"];
                if ([exp respondsToSelector:@selector(boolValue)] && [exp boolValue]) {
                    return NO;
                }
            } @catch (__unused NSException *e) {}
            break;
        }
        resp = resp.nextResponder;
        rdepth++;
    }

    CGRect b = mruView.bounds;
    return (b.size.width >= 240.0 && b.size.height >= b.size.width * 1.18);
}

static void ccfix_alignLabelsLeft(UIView *view, NSUInteger depth) {
    if (!view || depth > 6) return;
    if ([view isKindOfClass:[UILabel class]]) {
        UILabel *lbl = (UILabel *)view;
        lbl.textAlignment = NSTextAlignmentLeft;
    }
    for (UIView *sub in view.subviews) {
        ccfix_alignLabelsLeft(sub, depth + 1);
    }
}

static void ccfix_forceLeftAlignLabelSubtree(UIView *labelView, CGFloat width) {
    if (!labelView || width < 40.0) return;
    for (UIView *sub in labelView.subviews) {
        if (sub.hidden || sub.alpha <= 0.01) continue;
        CGRect sf = sub.frame;
        if (sf.size.width > 1.0 && sf.size.height > 1.0) {
            sf.origin.x = 0.0;
            sf.size.width = width;
            sub.frame = sf;
            for (UIView *inner in sub.subviews) {
                if (inner.hidden || inner.alpha <= 0.01) continue;
                CGRect inf = inner.frame;
                if (inf.size.width > 1.0 && inf.size.height > 1.0 && inf.origin.x > 4.0) {
                    inf.origin.x = 0.0;
                    inner.frame = inf;
                }
            }
        }
    }
    ccfix_alignLabelsLeft(labelView, 0);
}

static void hook_mruHeaderLayoutSubviews(UIView *self, SEL _cmd) {
    if (orig_mruHeaderLayoutSubviews) {
        orig_mruHeaderLayoutSubviews(self, _cmd);
    }
    if (![NSStringFromClass(self.class) isEqualToString:@"MRUNowPlayingHeaderView"]) return;
    if (!ccfix_isTallMediaCard(self)) return;
    CGFloat W = self.bounds.size.width;
    CGFloat H = self.bounds.size.height;
    if (W < 100.0 || H < 16.0) return;

    UIView *labelView = nil;
    @try { labelView = [self valueForKey:@"_labelView"]; } @catch (__unused NSException *e) {}
    if ([labelView isKindOfClass:[UIView class]]) {
        labelView.hidden = NO;
        labelView.alpha = 1.0;
        labelView.frame = CGRectMake(0.0, 0.0, W, H);
        ccfix_forceLeftAlignLabelSubtree(labelView, W);
    }
    UIView *hdrRoute = nil;
    @try { hdrRoute = [self valueForKey:@"_routingButton"]; } @catch (__unused NSException *e) {}
    if ([hdrRoute isKindOfClass:[UIView class]]) {
        hdrRoute.hidden = YES;
    }
}

static void hook_mruLabelLayoutSubviews(UIView *self, SEL _cmd) {
    if (orig_mruLabelLayoutSubviews) {
        orig_mruLabelLayoutSubviews(self, _cmd);
    }
    if (![NSStringFromClass(self.class) isEqualToString:@"MRUNowPlayingLabelView"]) return;
    if (!ccfix_isTallMediaCard(self)) return;
    CGFloat W = self.bounds.size.width;
    if (W < 100.0) return;
    ccfix_forceLeftAlignLabelSubtree(self, W);
}

static BOOL ccfix_viewContainsControlOtherText(UIView *view, NSUInteger depth) {
    if (!view || depth > 4) return NO;
    if ([view isKindOfClass:[UILabel class]]) {
        NSString *t = [(UILabel *)view text];
        if (t.length > 0 && ([t containsString:@"Control Other"] || [t containsString:@"Speakers & TVs"])) {
            return YES;
        }
    }
    for (UIView *sub in view.subviews) {
        if (ccfix_viewContainsControlOtherText(sub, depth + 1)) return YES;
    }
    return NO;
}

static void hook_mruCCViewLayoutSubviews(UIView *self, SEL _cmd) {
    if (orig_mruCCViewLayoutSubviews) {
        orig_mruCCViewLayoutSubviews(self, _cmd);
    }
    if (![NSStringFromClass(self.class) isEqualToString:@"MRUControlCenterView"]) return;
    @try {
        id moreBtn = [self valueForKey:@"_moreButton"];
        if ([moreBtn isKindOfClass:[UIView class]]) {
            [(UIView *)moreBtn setHidden:YES];
            [(UIView *)moreBtn setAlpha:0.0];
        }
    } @catch (__unused NSException *e) {}
    for (UIView *sub in self.subviews) {
        NSString *cls = NSStringFromClass(sub.class);
        if ([cls isEqualToString:@"MRUControlCenterButton"] ||
            [cls containsString:@"MoreButton"] ||
            [cls containsString:@"RoutingFooter"] ||
            ccfix_viewContainsControlOtherText(sub, 0)) {
            sub.hidden = YES;
            sub.alpha = 0.0;
        }
    }
}

static void hook_mruLayoutSubviews(UIView *self, SEL _cmd) {
    if (orig_mruLayoutSubviews) {
        orig_mruLayoutSubviews(self, _cmd);
    }
    if (!ccfix_isTallMediaCard(self)) return;
    CGRect b = self.bounds;
    CGFloat W = b.size.width;
    CGFloat H = b.size.height;

    UIView *anc = self.superview;
    UIView *ccView = nil;
    NSUInteger depth = 0;
    while (anc && depth < 10) {
        NSString *cls = NSStringFromClass(anc.class);
        if ([cls isEqualToString:@"MRUControlCenterView"]) {
            ccView = anc;
            break;
        }
        anc = anc.superview;
        depth++;
    }

    UIView *artworkView = nil;
    UIView *headerView = nil;
    UIView *timeView = nil;
    UIView *transportView = nil;
    UIView *volumeView = nil;
    UIView *routingBtn = nil;

    @try { artworkView = [self valueForKey:@"_artworkView"]; } @catch (__unused NSException *e) {}
    @try { headerView = [self valueForKey:@"_headerView"]; } @catch (__unused NSException *e) {}
    @try { timeView = [self valueForKey:@"_timeControlsView"]; } @catch (__unused NSException *e) {}
    @try { transportView = [self valueForKey:@"_transportControlsView"]; } @catch (__unused NSException *e) {}
    @try { volumeView = [self valueForKey:@"_volumeControlsView"]; } @catch (__unused NSException *e) {}

    if (!artworkView || !headerView || !transportView) return;

    if (ccView) {
        @try { routingBtn = [ccView valueForKey:@"_routingButton"]; } @catch (__unused NSException *e) {}
    }
    if (!routingBtn) {
        @try { routingBtn = [headerView valueForKey:@"_routingButton"]; } @catch (__unused NSException *e) {}
    }

    CGFloat padX = 24.0;
    CGFloat contentW = W - 2.0 * padX;
    CGFloat topPad = 24.0;
    CGFloat bottomPad = 22.0;
    CGFloat headerH = 48.0;
    CGFloat timeH = (timeView && !timeView.hidden) ? 34.0 : 0.0;
    CGFloat transportH = 48.0;
    CGFloat volumeH = (volumeView && !volumeView.hidden) ? 34.0 : 0.0;

    CGFloat gapArtHeader = 18.0;
    CGFloat gapHeaderTime = timeH > 0 ? 12.0 : 0.0;
    CGFloat gapTimeTrans = 14.0;
    CGFloat gapTransVol = volumeH > 0 ? 16.0 : 0.0;

    CGFloat fixedControlsH = headerH + gapHeaderTime + timeH + gapTimeTrans + transportH + gapTransVol + volumeH;
    CGFloat availArtH = H - topPad - bottomPad - gapArtHeader - fixedControlsH;
    CGFloat artSide = MIN(contentW, availArtH);
    if (artSide < 120.0) artSide = 120.0;

    CGFloat totalH = artSide + gapArtHeader + fixedControlsH;
    CGFloat y = MAX(topPad, floor((H - totalH) * 0.5));

    artworkView.hidden = NO;
    artworkView.alpha = 1.0;
    artworkView.frame = CGRectMake(floor((W - artSide) * 0.5), y, artSide, artSide);
    artworkView.layer.cornerRadius = 16.0;
    artworkView.layer.cornerCurve = kCACornerCurveContinuous;
    artworkView.clipsToBounds = YES;
    [artworkView setNeedsLayout];
    [artworkView layoutIfNeeded];
    y += artSide + gapArtHeader;

    headerView.hidden = NO;
    headerView.alpha = 1.0;
    headerView.frame = CGRectMake(padX, y, contentW, headerH);
    [headerView setNeedsLayout];
    [headerView layoutIfNeeded];
    UIView *labelView = nil;
    @try { labelView = [headerView valueForKey:@"_labelView"]; } @catch (__unused NSException *e) {}
    if ([labelView isKindOfClass:[UIView class]]) {
        labelView.hidden = NO;
        labelView.alpha = 1.0;
        labelView.frame = CGRectMake(0.0, 0.0, contentW, headerH);
        [labelView setNeedsLayout];
        [labelView layoutIfNeeded];
        labelView.frame = CGRectMake(0.0, 0.0, contentW, headerH);
        ccfix_forceLeftAlignLabelSubtree(labelView, contentW);
    } else {
        ccfix_alignLabelsLeft(headerView, 0);
    }
    UIView *hdrRoute = nil;
    @try { hdrRoute = [headerView valueForKey:@"_routingButton"]; } @catch (__unused NSException *e) {}
    if (hdrRoute && hdrRoute != routingBtn) {
        hdrRoute.hidden = YES;
    }
    y += headerH + gapHeaderTime;

    if (timeView && timeH > 0) {
        timeView.hidden = NO;
        timeView.alpha = 1.0;
        timeView.frame = CGRectMake(padX, y, contentW, timeH);
        [timeView setNeedsLayout];
        [timeView layoutIfNeeded];
        y += timeH;
    }
    y += gapTimeTrans;

    CGFloat routeSize = 40.0;
    BOOL placeRouteBeside = (routingBtn && routingBtn.superview != nil);
    CGFloat transW = placeRouteBeside ? (contentW - routeSize - 10.0) : contentW;
    transportView.hidden = NO;
    transportView.alpha = 1.0;
    transportView.frame = CGRectMake(padX, y, transW, transportH);
    [transportView setNeedsLayout];
    [transportView layoutIfNeeded];

    if (placeRouteBeside) {
        CGRect routeInSelf = CGRectMake(padX + contentW - routeSize,
                                        y + floor((transportH - routeSize) * 0.5),
                                        routeSize, routeSize);
        CGRect routeFrame = (routingBtn.superview == self)
                                ? routeInSelf
                                : [self convertRect:routeInSelf toView:routingBtn.superview];
        routingBtn.hidden = NO;
        routingBtn.alpha = 1.0;
        routingBtn.frame = routeFrame;
    }
    y += transportH + gapTransVol;

    if (volumeView && volumeH > 0) {
        volumeView.hidden = NO;
        volumeView.alpha = 1.0;
        volumeView.frame = CGRectMake(padX, y, contentW, volumeH);
        [volumeView setNeedsLayout];
        [volumeView layoutIfNeeded];
    }
}

/* ---- Responsive Connectivity 4x2 / 4x4 / 4x6 layout + clean modal tracking ---- */

static BOOL ccfix_isInGridCollectionOnly(UIView *view) {
    UIView *v = view;
    BOOL inGrid = NO;
    NSUInteger depth = 0;
    while (v && depth < 18) {
        NSString *cls = NSStringFromClass(v.class);
        if ([cls containsString:@"TransitionView"] || [cls containsString:@"Presentation"]) {
            return NO;
        }
        if ([cls isEqualToString:@"CCUIModuleCollectionView"]) {
            inGrid = YES;
        }
        v = v.superview;
        depth++;
    }
    return inGrid;
}

static void hook_connViewDidLayout(UIViewController *self, SEL _cmd) {
    if (orig_connViewDidLayout) {
        orig_connViewDidLayout(self, _cmd);
    }
    if (![NSStringFromClass(self.class) isEqualToString:@"CCUIConnectivityModuleViewController"]) {
        return;
    }
    if (gCCFixConnectivityModalExpanded) return;
    BOOL expanded = NO;
    @try { expanded = [[self valueForKey:@"_expanded"] boolValue]; } @catch (__unused NSException *e) {}
    if (expanded || !self.view) return;
    /* Never reflow during expanded modal presentation/dismissal transitions! */
    if (!ccfix_isInGridCollectionOnly(self.view)) return;

    UIViewController *p = self.parentViewController;
    while (p) {
        if ([NSStringFromClass(p.class) containsString:@"ContentModuleContainerViewController"]) {
            @try {
                id exp = [p valueForKey:@"expanded"];
                if ([exp respondsToSelector:@selector(boolValue)] && [exp boolValue]) {
                    return;
                }
            } @catch (__unused NSException *e) {}
            break;
        }
        p = p.parentViewController;
    }

    CGRect b = self.view.bounds;
    CGFloat W = b.size.width;
    CGFloat H = b.size.height;
    /* Keep stock 2x2 Connectivity 100% untouched; only reflow when resized to 4x2 / 4x4 / 4x6. */
    if (W < 230.0 && H < 230.0) return;

    NSMutableArray<UIViewController *> *btnVCs = [NSMutableArray array];
    for (UIViewController *child in self.childViewControllers) {
        if (child.view) [btnVCs addObject:child];
    }
    if (btnVCs.count < 4) return;

    BOOL showLabels = (H >= 240.0);
    NSUInteger cols = (H < 210.0) ? 3 : 2;
    NSUInteger rows = (btnVCs.count + cols - 1) / cols;
    CGFloat padX = 16.0;
    CGFloat padY = (H >= 360.0) ? 24.0 : 16.0;
    CGFloat cellW = (W - 2.0 * padX) / (CGFloat)cols;
    CGFloat cellH = (H - 2.0 * padY) / (CGFloat)rows;

    SEL setLblSel = NSSelectorFromString(@"setLabelsVisible:");
    for (NSUInteger i = 0; i < btnVCs.count; i++) {
        UIViewController *vc = btnVCs[i];
        NSUInteger r = i / cols;
        NSUInteger c = i % cols;
        vc.view.hidden = NO;
        vc.view.alpha = 1.0;
        vc.view.layer.opacity = 1.0f;
        if ([vc respondsToSelector:setLblSel]) {
            ((void (*)(id, SEL, BOOL))objc_msgSend)(vc, setLblSel, showLabels);
        }
        vc.view.frame = CGRectMake(floor(padX + c * cellW),
                                   floor(padY + r * cellH),
                                   floor(cellW),
                                   floor(cellH));
        [vc.view setNeedsLayout];
        [vc.view layoutIfNeeded];
    }
}

static BOOL ccfix_isNowPlayingObj(id obj) {
    if (!obj) return NO;
    NSString *mid = ccfix_baseIdentifier(ccfix_moduleIdentifier(obj));
    if ([mid isEqualToString:kCCFixNowPlayingID]) return YES;
    if ([mid isEqualToString:kCCFixAudioID] || [mid isEqualToString:kCCFixDisplayID]) return NO;
    NSString *cls = NSStringFromClass([obj class]);
    if ([cls containsString:@"Volume"] || [cls containsString:@"Audio"]) return NO;
    if ([cls containsString:@"NowPlaying"] || [cls isEqualToString:@"MediaControlsModule"]) return YES;
    if ([obj isKindOfClass:[UIViewController class]]) {
        for (UIViewController *ch in [(UIViewController *)obj childViewControllers]) {
            NSString *ccls = NSStringFromClass(ch.class);
            if ([ccls containsString:@"Volume"] || [ccls containsString:@"Audio"]) return NO;
            if ([ccls containsString:@"NowPlaying"] || [ccls isEqualToString:@"MediaControlsModule"]) return YES;
        }
    }
    return NO;
}

static BOOL ccfix_isConnectivityObj(id obj) {
    if (!obj) return NO;
    NSString *mid = ccfix_baseIdentifier(ccfix_moduleIdentifier(obj));
    if ([mid isEqualToString:kCCFixConnectivityID]) return YES;
    NSString *cls = NSStringFromClass([obj class]);
    if ([cls containsString:@"Connectivity"]) return YES;
    if ([obj isKindOfClass:[UIViewController class]]) {
        for (UIViewController *ch in [(UIViewController *)obj childViewControllers]) {
            if ([NSStringFromClass(ch.class) containsString:@"Connectivity"]) {
                return YES;
            }
        }
    }
    return NO;
}

static void hook_willOpenExpanded(id self, SEL _cmd, id collectionVC, id moduleObj) {
    /* Guarantee no leftover CCAster edit-mode blocker (tag 181017) can cover the expanded module */
    ccfix_hideAllModuleEditBlockers(gCCFixOverlay);
    if ([moduleObj isKindOfClass:[UIViewController class]] && [(UIViewController *)moduleObj isViewLoaded]) {
        ccfix_setModuleEditBlockersHidden([(UIViewController *)moduleObj view], YES, 0);
    }
    if (ccfix_isNowPlayingObj(moduleObj)) {
        gCCFixNowPlayingModalExpanded = YES;
    } else if (ccfix_isConnectivityObj(moduleObj)) {
        gCCFixConnectivityModalExpanded = YES;
    }
    if (orig_willOpenExpanded) {
        orig_willOpenExpanded(self, _cmd, collectionVC, moduleObj);
    }
}

static void hook_didCloseExpanded(id self, SEL _cmd, id collectionVC, id moduleObj) {
    if (orig_didCloseExpanded) {
        orig_didCloseExpanded(self, _cmd, collectionVC, moduleObj);
    }
    if (ccfix_isNowPlayingObj(moduleObj)) {
        gCCFixNowPlayingModalExpanded = NO;
    } else if (ccfix_isConnectivityObj(moduleObj)) {
        gCCFixConnectivityModalExpanded = NO;
    }
}

static void hook_collectionWillCloseExpanded(id self, SEL _cmd, id containerVC, id moduleObj) {
    ccfix_findCCAsterImage();
    if (gCCFixCCAsterVerified &&
        (ccfix_isNowPlayingObj(moduleObj) || ccfix_isNowPlayingObj(containerVC))) {
        typedef void (*WillCloseFn)(id, SEL, id, id);
        WillCloseFn appleOrig = *(const WillCloseFn *)(gCCFixCCAsterBase + 0xa3500);
        if (appleOrig && appleOrig != orig_collectionWillCloseExpanded) {
            /*
             * Bypass CCAster's custom Media Player close hack (0x59cf4..0x5a698) which:
             *  - creates a separate overlay UIWindow with white-flashing Metal snapshots,
             *  - prematurely calls didTransitionToExpandedContentMode:NO + setLayout:0 BEFORE
             *    Apple's dismissal transition begins (corrupting subsequent Media expands into
             *    a fullscreen stretched layout), and
             *  - hides presentedVC.view so Apple's native spring shrink animation cannot run.
             */
            UIViewController *overlay = gCCFixOverlay;
            Class coordCls = NSClassFromString(@"CCAsterCoordinator");
            SEL sharedSel = NSSelectorFromString(@"shared");
            id coord = (coordCls && [coordCls respondsToSelector:sharedSel])
                           ? ((id (*)(id, SEL))objc_msgSend)(coordCls, sharedSel)
                           : nil;
            if (coord && overlay) {
                SEL dupSel = NSSelectorFromString(@"animateOwnedDuplicateHostForOverlay:presented:");
                if ([coord respondsToSelector:dupSel]) {
                    ((void (*)(id, SEL, id, BOOL))objc_msgSend)(coord, dupSel, overlay, YES);
                }
                SEL qaSel = NSSelectorFromString(@"setQuickAccessButtonsHidden:forOverlay:animated:");
                if ([coord respondsToSelector:qaSel]) {
                    ((void (*)(id, SEL, BOOL, id, BOOL))objc_msgSend)(coord, qaSel, NO, overlay, YES);
                }
                SEL indSel = NSSelectorFromString(@"updatePageIndicatorsForOverlay:");
                if ([coord respondsToSelector:indSel]) {
                    ((void (*)(id, SEL, id))objc_msgSend)(coord, indSel, overlay);
                }
                SEL radSel = NSSelectorFromString(@"applyClosingCompactRadiusToModule:overlay:sourceObject:");
                if ([coord respondsToSelector:radSel]) {
                    ((void (*)(id, SEL, id, id, id))objc_msgSend)(coord, radSel, containerVC, overlay, moduleObj);
                }
            }
            appleOrig(self, _cmd, containerVC, moduleObj);
            return;
        }
    }
    if (orig_collectionWillCloseExpanded) {
        orig_collectionWillCloseExpanded(self, _cmd, containerVC, moduleObj);
    }
}

static void ccfix_hideBlockersInPresentationController(id presCtrl) {
    if (!presCtrl) return;
    UIViewController *pvc = nil;
    UIView *cv = nil;
    @try { pvc = [presCtrl valueForKey:@"presentedViewController"]; } @catch (__unused NSException *e) {}
    @try { cv = [presCtrl valueForKey:@"containerView"]; } @catch (__unused NSException *e) {}
    if ([pvc isKindOfClass:[UIViewController class]] && pvc.isViewLoaded) {
        ccfix_setModuleEditBlockersHidden(pvc.view, YES, 0);
    }
    if ([cv isKindOfClass:[UIView class]]) {
        ccfix_setModuleEditBlockersHidden(cv, YES, 0);
    }
}

static void hook_containerPresWillBegin(id self, SEL _cmd) {
    ccfix_hideBlockersInPresentationController(self);
    if (orig_containerPresWillBegin) {
        orig_containerPresWillBegin(self, _cmd);
    }
    ccfix_hideBlockersInPresentationController(self);
}

static void hook_detailPresWillBegin(id self, SEL _cmd) {
    ccfix_hideBlockersInPresentationController(self);
    if (orig_detailPresWillBegin) {
        orig_detailPresWillBegin(self, _cmd);
    }
    ccfix_hideBlockersInPresentationController(self);
}

static void hook_containerPresDismissWillBegin(id self, SEL _cmd) {
    ccfix_findCCAsterImage();
    BOOL bypassConn = NO;
    if (gCCFixCCAsterVerified) {
        UIViewController *presented = nil;
        @try { presented = [self valueForKey:@"presentedViewController"]; } @catch (__unused NSException *e) {}
        if (ccfix_isConnectivityObj(presented)) {
            bypassConn = YES;
        }
    }
    if (bypassConn) {
        /*
         * Setting CCAster's 0xa3321 latch around dismissalTransitionWillBegin makes CCAster's
         * hook (0x5b47c) jump directly to Apple's original CCUIContentModuleContainerPresentationController
         * dismissal spring animation (0x5bb54), skipping CCAster's broken full-screen snapshot
         * fade-out overlay window.
         */
        uint8_t *p321 = (uint8_t *)(gCCFixCCAsterBase + 0xa3321);
        uint8_t prev = *p321;
        *p321 = 1;
        if (orig_containerPresDismissWillBegin) {
            orig_containerPresDismissWillBegin(self, _cmd);
        }
        *p321 = prev;
        return;
    }
    if (orig_containerPresDismissWillBegin) {
        orig_containerPresDismissWillBegin(self, _cmd);
    }
}

/* ---- Grid metrics & flexible resizing ---- */

static BOOL ccfix_isValidGridRect(NSUInteger x, NSUInteger localY, NSUInteger w, NSUInteger h) {
    if (w == 0 || h == 0 || x + w > kCCFixGridCols || localY + h > kCCFixGridRows) return NO;
    if (w >= 3) return (w == kCCFixGridCols && x == 0);
    if (x <= 1 && x + w > 2) return NO;
    return YES;
}

static void ccfix_gridMetrics(id coordinator, CGFloat *outUnit, CGFloat *outSpacing) {
    CGFloat unit = 68.0;
    CGFloat spacing = 14.0;
    SEL ptSel = NSSelectorFromString(@"catalogPointSizeForLayoutSize:");
    if (coordinator && [coordinator respondsToSelector:ptSel]) {
        CGSize s11 = ((CGSize (*)(id, SEL, CCUILayoutSize))objc_msgSend)(
            coordinator, ptSel, (CCUILayoutSize){ 1, 1 });
        CGSize s21 = ((CGSize (*)(id, SEL, CCUILayoutSize))objc_msgSend)(
            coordinator, ptSel, (CCUILayoutSize){ 2, 1 });
        if (s11.width > 20.0 && s11.width < 200.0) {
            unit = s11.width;
            CGFloat sp = s21.width - 2.0 * unit;
            if (sp >= 2.0 && sp <= 48.0) spacing = sp;
        }
    }
    if (outUnit) *outUnit = unit;
    if (outSpacing) *outSpacing = spacing;
}

static BOOL ccfix_isNowPlaying(NSString *identifier, CCUILayoutSize base) {
    return [ccfix_baseIdentifier(identifier) isEqualToString:kCCFixNowPlayingID] &&
           base.width == 2 && base.height == 2;
}

static BOOL ccfix_isConnectivity(NSString *identifier, CCUILayoutSize base) {
    return [ccfix_baseIdentifier(identifier) isEqualToString:kCCFixConnectivityID] &&
           base.width == 2 && base.height == 2;
}

static BOOL hook_supportsResizing(id self, SEL _cmd, NSString *identifier) {
    if ([ccfix_baseIdentifier(identifier) isEqualToString:kCCFixConnectivityID]) {
        return YES;
    }
    return orig_supportsResizing ? orig_supportsResizing(self, _cmd, identifier) : NO;
}

static CCUILayoutSize hook_resizeCandidate(id self, SEL _cmd, NSString *identifier,
                                           CCUILayoutSize base, CCUILayoutSize start,
                                           CGPoint translation) {
    if (ccfix_isNowPlaying(identifier, base)) {
        CGFloat unit = 68.0, spacing = 14.0;
        ccfix_gridMetrics(self, &unit, &spacing);
        CGFloat step = unit + spacing;
        CGFloat rawW = (CGFloat)start.width + translation.x / step;
        CGFloat rawH = (CGFloat)start.height + translation.y / step;

        if (rawH >= 6.5) return (CCUILayoutSize){ 4, 7 };
        if (rawH >= 5.0) return (CCUILayoutSize){ 4, 6 };
        if (rawH >= 3.0) return (CCUILayoutSize){ 4, 4 };
        if (rawW >= 3.0) {
            if (rawH < 1.5) return (CCUILayoutSize){ 4, 1 };
            return (CCUILayoutSize){ 4, 2 };
        }
        return (CCUILayoutSize){ 2, 2 };
    }
    if (ccfix_isConnectivity(identifier, base)) {
        CGFloat unit = 68.0, spacing = 14.0;
        ccfix_gridMetrics(self, &unit, &spacing);
        CGFloat step = unit + spacing;
        CGFloat rawW = (CGFloat)start.width + translation.x / step;
        CGFloat rawH = (CGFloat)start.height + translation.y / step;

        if (rawH >= 5.0) return (CCUILayoutSize){ 4, 6 };
        if (rawH >= 3.0) return (CCUILayoutSize){ 4, 4 };
        if (rawW >= 3.0) return (CCUILayoutSize){ 4, 2 };
        return (CCUILayoutSize){ 2, 2 };
    }
    return orig_resizeCandidate ? orig_resizeCandidate(self, _cmd, identifier, base, start, translation) : start;
}

static CGRect hook_liveResizeFrame(id self, SEL _cmd, NSString *identifier,
                                   CCUILayoutSize base, CCUILayoutSize startSize,
                                   CGRect startFrame, CGPoint translation) {
    BOOL isNP = ccfix_isNowPlaying(identifier, base);
    BOOL isConn = ccfix_isConnectivity(identifier, base);
    if (isNP || isConn) {
        CGFloat unit = 68.0, spacing = 14.0;
        ccfix_gridMetrics(self, &unit, &spacing);
        CGFloat minW = 2.0 * unit + spacing;
        CGFloat maxW = 4.0 * unit + 3.0 * spacing;
        CGFloat maxRows = isNP ? 7.0 : 6.0;
        CGFloat maxH = maxRows * unit + (maxRows - 1.0) * spacing;

        CGFloat w = startFrame.size.width + translation.x;
        if (w < minW) w = minW;
        if (w > maxW) w = maxW;

        CGFloat midW = 0.5 * (minW + maxW);
        CGFloat minH = (isNP && w >= midW) ? unit : (2.0 * unit + spacing);
        CGFloat h = startFrame.size.height + translation.y;
        if (h < minH) h = minH;
        if (h > maxH) h = maxH;

        CGFloat tallStart = 2.0 * unit + spacing;
        CGFloat tallFull = 3.0 * unit + 2.0 * spacing;
        if (h > tallStart && w < maxW) {
            CGFloat t = (h - tallStart) / MAX(1.0, (tallFull - tallStart));
            if (t > 1.0) t = 1.0;
            CGFloat promotedW = minW + t * (maxW - minW);
            if (promotedW > w) w = promotedW;
        }
        return CGRectMake(startFrame.origin.x, startFrame.origin.y, w, h);
    }
    return orig_liveResizeFrame ? orig_liveResizeFrame(self, _cmd, identifier, base, startSize, startFrame, translation)
                                : startFrame;
}

typedef struct CCFixTileInfo {
    NSUInteger x;
    NSUInteger globalY;
    NSUInteger w;
    NSUInteger h;
} CCFixTileInfo;

static BOOL ccfix_rectsOverlap(NSUInteger ax, NSUInteger ay, NSUInteger aw, NSUInteger ah,
                               NSUInteger bx, NSUInteger by, NSUInteger bw, NSUInteger bh) {
    return (ax < bx + bw) && (bx < ax + aw) && (ay < by + bh) && (by < ay + ah);
}

static BOOL ccfix_gridIsFree(const uint8_t grid[CCFIX_MAX_PAGES][CCFIX_GRID_ROWS][CCFIX_GRID_COLS],
                             NSUInteger page, NSUInteger x, NSUInteger localY, NSUInteger w, NSUInteger h) {
    if (page >= kCCFixMaxPages || !ccfix_isValidGridRect(x, localY, w, h)) return NO;
    for (NSUInteger dy = 0; dy < h; dy++) {
        for (NSUInteger dx = 0; dx < w; dx++) {
            if (grid[page][localY + dy][x + dx]) return NO;
        }
    }
    return YES;
}

static void ccfix_gridMark(uint8_t grid[CCFIX_MAX_PAGES][CCFIX_GRID_ROWS][CCFIX_GRID_COLS],
                           NSUInteger page, NSUInteger x, NSUInteger localY, NSUInteger w, NSUInteger h, uint8_t val) {
    if (page >= kCCFixMaxPages) return;
    for (NSUInteger dy = 0; dy < h && localY + dy < kCCFixGridRows; dy++) {
        for (NSUInteger dx = 0; dx < w && x + dx < kCCFixGridCols; dx++) {
            grid[page][localY + dy][x + dx] = val;
        }
    }
}

static BOOL ccfix_findSlotOnPage(const uint8_t grid[CCFIX_MAX_PAGES][CCFIX_GRID_ROWS][CCFIX_GRID_COLS],
                                 NSUInteger page, NSUInteger w, NSUInteger h,
                                 NSUInteger prefX, NSUInteger prefLocalY, BOOL preferNearest,
                                 NSUInteger *outX, NSUInteger *outLocalY) {
    if (page >= kCCFixMaxPages || h > kCCFixGridRows || w > kCCFixGridCols) return NO;
    BOOL found = NO;
    NSInteger bestScore = NSIntegerMax;
    NSUInteger bestX = 0, bestY = 0;

    for (NSUInteger ly = 0; ly + h <= kCCFixGridRows; ly++) {
        for (NSUInteger cx = 0; cx + w <= kCCFixGridCols; cx++) {
            if (!ccfix_gridIsFree(grid, page, cx, ly, w, h)) continue;
            if (!preferNearest) {
                *outX = cx;
                *outLocalY = ly;
                return YES;
            }
            NSInteger dx = (NSInteger)cx - (NSInteger)prefX;
            if (dx < 0) dx = -dx;
            NSInteger dy = (NSInteger)ly - (NSInteger)prefLocalY;
            if (dy < 0) dy = -dy;
            NSInteger upwardPenalty = (ly < prefLocalY) ? 1 : 0;
            NSInteger score = (dx + dy) * 4 + upwardPenalty * 2;
            if (!found || score < bestScore ||
                (score == bestScore && (ly < bestY || (ly == bestY && cx < bestX)))) {
                found = YES;
                bestScore = score;
                bestX = cx;
                bestY = ly;
            }
        }
    }
    if (found) {
        *outX = bestX;
        *outLocalY = bestY;
    }
    return found;
}

static CCUILayoutSize ccfix_moduleSize(id coordinator, NSString *mid,
                                       NSDictionary *sizesPref, UIViewController *vc,
                                       CGFloat unit, CGFloat spacing) {
    id szObj = sizesPref[mid];
    if ([szObj isKindOfClass:[NSArray class]] && [(NSArray *)szObj count] >= 2) {
        NSUInteger w = [[(NSArray *)szObj objectAtIndex:0] unsignedIntegerValue];
        NSUInteger h = [[(NSArray *)szObj objectAtIndex:1] unsignedIntegerValue];
        if (w >= 1 && w <= kCCFixGridCols && h >= 1 && h <= kCCFixGridRows) {
            return (CCUILayoutSize){ w, h };
        }
    }
    SEL catSel = NSSelectorFromString(@"catalogLayoutSizeForIdentifier:");
    if (coordinator && [coordinator respondsToSelector:catSel]) {
        CCUILayoutSize cs = ((CCUILayoutSize (*)(id, SEL, NSString *))objc_msgSend)(coordinator, catSel, mid);
        if (cs.width >= 1 && cs.width <= kCCFixGridCols && cs.height >= 1 && cs.height <= kCCFixGridRows) {
            SEL curSel = NSSelectorFromString(@"currentResizeSizeForIdentifier:base:");
            if ([coordinator respondsToSelector:curSel]) {
                CCUILayoutSize cur = ((CCUILayoutSize (*)(id, SEL, NSString *, CCUILayoutSize))objc_msgSend)(
                    coordinator, curSel, mid, cs);
                if (cur.width >= 1 && cur.width <= kCCFixGridCols && cur.height >= 1 && cur.height <= kCCFixGridRows) {
                    return cur;
                }
            }
            return cs;
        }
    }
    if (vc.view && unit > 10.0) {
        CGFloat step = unit + spacing;
        NSInteger w = (NSInteger)llround((vc.view.bounds.size.width + spacing) / step);
        NSInteger h = (NSInteger)llround((vc.view.bounds.size.height + spacing) / step);
        if (w < 1) w = 1;
        if (w > (NSInteger)kCCFixGridCols) w = (NSInteger)kCCFixGridCols;
        if (h < 1) h = 1;
        if (h > (NSInteger)kCCFixGridRows) h = (NSInteger)kCCFixGridRows;
        return (CCUILayoutSize){ (NSUInteger)w, (NSUInteger)h };
    }
    return (CCUILayoutSize){ 1, 1 };
}

static BOOL hook_applyGridResize(id self, SEL _cmd, NSString *identifier,
                                 CCUILayoutSize targetSize, UIViewController *overlay) {
    if (!identifier.length || targetSize.width == 0 || targetSize.height == 0 ||
        targetSize.width > kCCFixGridCols || targetSize.height > kCCFixGridRows) {
        return NO;
    }
    if (orig_applyGridResize && orig_applyGridResize(self, _cmd, identifier, targetSize, overlay)) {
        return YES;
    }
    if (gCCFixInFlexibleResize || !overlay.view) {
        return NO;
    }

    SEL movePageSel = NSSelectorFromString(@"applyExplicitGridMoveFrom:toOrigin:onPage:overlay:");
    if (![self respondsToSelector:movePageSel]) {
        return NO;
    }

    gCCFixInFlexibleResize = YES;
    BOOL success = NO;

    @autoreleasepool {
        CFPreferencesAppSynchronize(kCCFixPrefsDomain);
        NSDictionary *originsPref = CFBridgingRelease(CFPreferencesCopyAppValue(CFSTR("ModuleGridOrigins"), kCCFixPrefsDomain));
        NSDictionary *sizesPref = CFBridgingRelease(CFPreferencesCopyAppValue(CFSTR("ModuleGridSizes"), kCCFixPrefsDomain));
        if (![originsPref isKindOfClass:[NSDictionary class]]) originsPref = @{};
        if (![sizesPref isKindOfClass:[NSDictionary class]]) sizesPref = @{};

        CGFloat unit = 68.0, spacing = 14.0;
        ccfix_gridMetrics(self, &unit, &spacing);
        CGFloat step = unit + spacing;

        CGPoint baseOrigin = CGPointZero;
        SEL baseSel = NSSelectorFromString(@"gridBaseOriginForOverlay:");
        if ([self respondsToSelector:baseSel]) {
            baseOrigin = ((CGPoint (*)(id, SEL, UIViewController *))objc_msgSend)(self, baseSel, overlay);
        }

        NSMutableDictionary<NSString *, UIViewController *> *vcById = [NSMutableDictionary dictionary];
        for (UIViewController *vc in ccfix_collectModules(overlay)) {
            NSString *mid = ccfix_moduleIdentifier(vc);
            if (mid.length) vcById[mid] = vc;
        }

        NSMutableDictionary<NSString *, NSValue *> *tiles = [NSMutableDictionary dictionary];
        NSMutableSet<NSString *> *allIds = [NSMutableSet setWithArray:originsPref.allKeys];
        [allIds addObjectsFromArray:vcById.allKeys];

        NSUInteger maxUsedPage = 0;
        for (NSString *mid in allIds) {
            NSUInteger x = 0, gy = 0;
            BOOL hasOrigin = NO;
            id origObj = originsPref[mid];
            if ([origObj isKindOfClass:[NSArray class]] && [(NSArray *)origObj count] >= 2) {
                x = [[(NSArray *)origObj objectAtIndex:0] unsignedIntegerValue];
                gy = [[(NSArray *)origObj objectAtIndex:1] unsignedIntegerValue];
                hasOrigin = YES;
            } else {
                UIViewController *vc = vcById[mid];
                if (vc.view && step > 10.0) {
                    NSInteger rx = (NSInteger)llround((vc.view.frame.origin.x - baseOrigin.x) / step);
                    NSInteger ry = (NSInteger)llround((vc.view.frame.origin.y - baseOrigin.y) / step);
                    if (rx < 0) rx = 0;
                    if (rx >= (NSInteger)kCCFixGridCols) rx = kCCFixGridCols - 1;
                    if (ry < 0) ry = 0;
                    x = (NSUInteger)rx;
                    gy = (NSUInteger)ry;
                    hasOrigin = YES;
                }
            }
            if (!hasOrigin) continue;
            CCUILayoutSize sz = ccfix_moduleSize(self, mid, sizesPref, vcById[mid], unit, spacing);
            NSUInteger pg = gy / kCCFixGridRows;
            if (pg >= kCCFixMaxPages) continue;
            if (pg > maxUsedPage) maxUsedPage = pg;
            CCFixTileInfo info = { x, gy, sz.width, sz.height };
            tiles[mid] = [NSValue valueWithBytes:&info objCType:@encode(CCFixTileInfo)];
        }

        NSValue *targetVal = tiles[identifier];
        if (!targetVal) {
            gCCFixInFlexibleResize = NO;
            return NO;
        }
        CCFixTileInfo curInfo = {0};
        [targetVal getValue:&curInfo];
        NSUInteger page = curInfo.globalY / kCCFixGridRows;
        NSUInteger curLocalY = curInfo.globalY % kCCFixGridRows;

        NSUInteger newLocalY = (curLocalY + targetSize.height <= kCCFixGridRows)
                                   ? curLocalY
                                   : (kCCFixGridRows - targetSize.height);
        NSUInteger newX = 0;
        if (targetSize.width >= 3) {
            newX = 0;
        } else if (targetSize.width == 2) {
            NSUInteger candX[2] = { (curInfo.x <= 1) ? 0 : 2, (curInfo.x <= 1) ? 2 : 0 };
            NSInteger bestPenalty = NSIntegerMax;
            for (int ci = 0; ci < 2; ci++) {
                NSUInteger cx = candX[ci];
                NSInteger hitCells = 0;
                for (NSString *mid in tiles) {
                    if ([mid isEqualToString:identifier]) continue;
                    CCFixTileInfo oi = {0};
                    [tiles[mid] getValue:&oi];
                    if (ccfix_rectsOverlap(cx, page * kCCFixGridRows + newLocalY, targetSize.width, targetSize.height,
                                           oi.x, oi.globalY, oi.w, oi.h)) {
                        hitCells += (NSInteger)(oi.w * oi.h);
                    }
                }
                BOOL coversOrig = (curInfo.x >= cx && curInfo.x < cx + targetSize.width);
                NSInteger penalty = hitCells * 2 + (coversOrig ? 0 : 3);
                if (penalty < bestPenalty) {
                    bestPenalty = penalty;
                    newX = cx;
                }
            }
        } else {
            newX = MIN(curInfo.x, kCCFixGridCols - 1);
        }

        NSUInteger newGlobalY = page * kCCFixGridRows + newLocalY;

        uint8_t grid[CCFIX_MAX_PAGES][CCFIX_GRID_ROWS][CCFIX_GRID_COLS];
        memset(grid, 0, sizeof(grid));
        ccfix_gridMark(grid, page, newX, newLocalY, targetSize.width, targetSize.height, 1);

        NSMutableArray<NSString *> *colliding = [NSMutableArray array];
        for (NSString *mid in tiles) {
            if ([mid isEqualToString:identifier]) continue;
            CCFixTileInfo oi = {0};
            [tiles[mid] getValue:&oi];
            if (ccfix_rectsOverlap(newX, newGlobalY, targetSize.width, targetSize.height,
                                   oi.x, oi.globalY, oi.w, oi.h)) {
                [colliding addObject:mid];
            } else {
                ccfix_gridMark(grid, oi.globalY / kCCFixGridRows, oi.x, oi.globalY % kCCFixGridRows, oi.w, oi.h, 1);
            }
        }

        [colliding sortUsingComparator:^NSComparisonResult(NSString *a, NSString *b) {
            CCFixTileInfo ia = {0}, ib = {0};
            [tiles[a] getValue:&ia];
            [tiles[b] getValue:&ib];
            if (ia.globalY != ib.globalY) return ia.globalY < ib.globalY ? NSOrderedAscending : NSOrderedDescending;
            if (ia.x != ib.x) return ia.x < ib.x ? NSOrderedAscending : NSOrderedDescending;
            return [a compare:b];
        }];

        NSMutableDictionary<NSString *, NSValue *> *destMap = [NSMutableDictionary dictionary];
        __block BOOL allPlaced = YES;
        for (NSString *mid in colliding) {
            CCFixTileInfo oi = {0};
            [tiles[mid] getValue:&oi];
            NSUInteger dx = 0, dly = 0, dpg = page;
            BOOL placed = ccfix_findSlotOnPage(grid, page, oi.w, oi.h, oi.x, oi.globalY % kCCFixGridRows, YES, &dx, &dly);
            if (!placed) {
                for (NSUInteger p = page + 1; p < kCCFixMaxPages; p++) {
                    if (ccfix_findSlotOnPage(grid, p, oi.w, oi.h, 0, 0, NO, &dx, &dly)) {
                        dpg = p;
                        placed = YES;
                        break;
                    }
                }
            }
            if (!placed) {
                allPlaced = NO;
                break;
            }
            ccfix_gridMark(grid, dpg, dx, dly, oi.w, oi.h, 1);
            if (dpg > maxUsedPage) maxUsedPage = dpg;
            CCFixTileInfo dest = { dx, dpg * kCCFixGridRows + dly, oi.w, oi.h };
            destMap[mid] = [NSValue valueWithBytes:&dest objCType:@encode(CCFixTileInfo)];
        }

        if (allPlaced) {
            typedef BOOL (*MoveOnPageFn)(id, SEL, NSString *, CCUILayoutPoint, NSUInteger, UIViewController *);
            MoveOnPageFn moveFn = (MoveOnPageFn)objc_msgSend;

            NSUInteger scratchStart = MIN(maxUsedPage + 1, kCCFixMaxPages - 1);
            uint8_t (*scratchGrid)[CCFIX_GRID_ROWS][CCFIX_GRID_COLS] = calloc(CCFIX_MAX_PAGES, sizeof(*scratchGrid));
            NSMutableArray<NSString *> *parked = [NSMutableArray array];

            [UIView performWithoutAnimation:^{
                for (NSString *mid in colliding) {
                    CCFixTileInfo dest = {0};
                    [destMap[mid] getValue:&dest];
                    CCUILayoutPoint pt = { dest.x, dest.globalY % kCCFixGridRows };
                    NSUInteger dpg = dest.globalY / kCCFixGridRows;
                    if (!moveFn(self, movePageSel, mid, pt, dpg, overlay)) {
                        BOOL didPark = NO;
                        if (scratchGrid) {
                            for (NSUInteger sp = scratchStart; sp < kCCFixMaxPages && !didPark; sp++) {
                                NSUInteger sx = 0, sly = 0;
                                if (ccfix_findSlotOnPage(scratchGrid, sp, dest.w, dest.h, 0, 0, NO, &sx, &sly)) {
                                    if (moveFn(self, movePageSel, mid, (CCUILayoutPoint){ sx, sly }, sp, overlay)) {
                                        ccfix_gridMark(scratchGrid, sp, sx, sly, dest.w, dest.h, 1);
                                        [parked addObject:mid];
                                        didPark = YES;
                                    }
                                }
                            }
                        }
                        if (!didPark) {
                            allPlaced = NO;
                            break;
                        }
                    }
                }

                if (allPlaced && (newX != curInfo.x || newLocalY != curLocalY)) {
                    if (!moveFn(self, movePageSel, identifier, (CCUILayoutPoint){ newX, newLocalY }, page, overlay)) {
                        allPlaced = NO;
                    }
                }

                if (allPlaced) {
                    for (NSString *mid in parked) {
                        CCFixTileInfo dest = {0};
                        [destMap[mid] getValue:&dest];
                        CCUILayoutPoint pt = { dest.x, dest.globalY % kCCFixGridRows };
                        NSUInteger dpg = dest.globalY / kCCFixGridRows;
                        if (!moveFn(self, movePageSel, mid, pt, dpg, overlay)) {
                            allPlaced = NO;
                            break;
                        }
                    }
                }
            }];
            free(scratchGrid);

            if (allPlaced && orig_applyGridResize) {
                success = orig_applyGridResize(self, _cmd, identifier, targetSize, overlay);
            }

            if (!success) {
                if (newX != curInfo.x || newLocalY != curLocalY) {
                    moveFn(self, movePageSel, identifier, (CCUILayoutPoint){ curInfo.x, curLocalY }, page, overlay);
                }
                for (NSString *mid in colliding) {
                    CCFixTileInfo oi = {0};
                    [tiles[mid] getValue:&oi];
                    moveFn(self, movePageSel, mid, (CCUILayoutPoint){ oi.x, oi.globalY % kCCFixGridRows },
                           oi.globalY / kCCFixGridRows, overlay);
                }
            } else {
                SEL normSel = NSSelectorFromString(@"normalizePagedLayoutForOverlay:");
                SEL visSel = NSSelectorFromString(@"updatePagedModuleVisibilityForOverlay:showAdjacent:");
                SEL indSel = NSSelectorFromString(@"updatePageIndicatorsForOverlay:");
                if ([self respondsToSelector:normSel]) {
                    ((void (*)(id, SEL, id))objc_msgSend)(self, normSel, overlay);
                }
                if ([self respondsToSelector:visSel]) {
                    ((void (*)(id, SEL, id, BOOL))objc_msgSend)(self, visSel, overlay, NO);
                }
                if ([self respondsToSelector:indSel]) {
                    ((void (*)(id, SEL, id))objc_msgSend)(self, indSel, overlay);
                }
            }
        }
    }

    gCCFixInFlexibleResize = NO;
    return success;
}

/* ---- Direct slider touch interception during Edit Mode ---- */

static UIView *hook_baseSliderHitTest(UIView *self, SEL _cmd, CGPoint pt, UIEvent *event) {
    if (ccfix_isEditingNow()) return nil;
    return orig_baseSliderHitTest ? orig_baseSliderHitTest(self, _cmd, pt, event) : nil;
}

static BOOL hook_baseSliderPointInside(UIView *self, SEL _cmd, CGPoint pt, UIEvent *event) {
    if (ccfix_isEditingNow()) return NO;
    return orig_baseSliderPointInside ? orig_baseSliderPointInside(self, _cmd, pt, event) : NO;
}

static BOOL hook_baseSliderBeginTrack(UIControl *self, SEL _cmd, UITouch *touch, UIEvent *event) {
    if (ccfix_isEditingNow()) return NO;
    return orig_baseSliderBeginTrack ? orig_baseSliderBeginTrack(self, _cmd, touch, event) : NO;
}

static BOOL hook_baseSliderContTrack(UIControl *self, SEL _cmd, UITouch *touch, UIEvent *event) {
    if (ccfix_isEditingNow()) return NO;
    return orig_baseSliderContTrack ? orig_baseSliderContTrack(self, _cmd, touch, event) : NO;
}

static UIView *hook_contSliderHitTest(UIView *self, SEL _cmd, CGPoint pt, UIEvent *event) {
    if (ccfix_isEditingNow()) return nil;
    return orig_contSliderHitTest ? orig_contSliderHitTest(self, _cmd, pt, event) : nil;
}

static UIView *hook_mruSliderHitTest(UIView *self, SEL _cmd, CGPoint pt, UIEvent *event) {
    if (ccfix_isEditingNow()) return nil;
    return orig_mruSliderHitTest ? orig_mruSliderHitTest(self, _cmd, pt, event) : nil;
}

/* ---- Core coordinator hooks ---- */

static void ccfix_tryInstallLateClassHooks(void);

static void hook_installOnOverlay(id self, SEL _cmd, UIViewController *controller) {
    if (orig_installOnOverlay) {
        orig_installOnOverlay(self, _cmd, controller);
    }
    if (controller) {
        gCCFixOverlay = controller;
        ccfix_tryInstallLateClassHooks();
        ccfix_tunePowerButtonInOverlay(controller);
    }
}

static void hook_installQuickAccess(id self, SEL _cmd, UIViewController *controller) {
    if (orig_installQuickAccess) {
        orig_installQuickAccess(self, _cmd, controller);
    }
    if (controller) {
        gCCFixOverlay = controller;
        ccfix_tunePowerButtonInOverlay(controller);
    }
}

static void hook_beginPresPanDiscovery(id self, SEL _cmd, UIViewController *overlay, id controller) {
    /* Suppress CCAster's pull-down overscroll page switch so fast CC pulls always land on Page 0 */
    (void)self;
    (void)_cmd;
    (void)overlay;
    (void)controller;
}

static void hook_presPanLinkFired(id self, SEL _cmd, CADisplayLink *link) {
    (void)self;
    (void)_cmd;
    if ([link isKindOfClass:[CADisplayLink class]]) {
        [link invalidate];
    }
}

static void hook_presPanDiscoveryLinkFired(id self, SEL _cmd, CADisplayLink *link) {
    (void)self;
    (void)_cmd;
    if ([link isKindOfClass:[CADisplayLink class]]) {
        [link invalidate];
    }
}

static void hook_pagePanned(id self, SEL _cmd, UIGestureRecognizer *gesture) {
    if (gesture && gesture.state == UIGestureRecognizerStateBegan) {
        if (CACurrentMediaTime() - gCCFixCCLastOpenTime < 0.24) {
            gesture.enabled = NO;
            gesture.enabled = YES;
            return;
        }
    }
    if (orig_pagePanned) {
        orig_pagePanned(self, _cmd, gesture);
    }
}

static void hook_setEditPresentation(id self, SEL _cmd, BOOL editing, UIViewController *overlay, BOOL animated) {
    gCCFixIsEditing = editing;
    gCCFixActiveModulePanGR = nil;
    gCCFixActiveResizePanGR = nil;
    ccfix_healCCAsterStuckFlags(YES);
    if (orig_setEditPresentation) {
        orig_setEditPresentation(self, _cmd, editing, overlay, animated);
    }
    BOOL actualEditing = ccfix_isEditingNow();
    gCCFixIsEditing = actualEditing;
    UIViewController *ov = overlay ?: gCCFixOverlay;
    ccfix_syncEditShield(ov, actualEditing);
    ccfix_setDismissalGesturesEnabled(ov, !actualEditing);
    ccfix_syncAllSlidersForEditing(ov, actualEditing);
    if (!actualEditing) {
        ccfix_hideAllModuleEditBlockers(ov);
    } else {
        __weak UIViewController *weakOv = ov;
        dispatch_async(dispatch_get_main_queue(), ^{
            if (ccfix_isEditingNow()) {
                ccfix_syncEditShield(weakOv, YES);
                ccfix_setDismissalGesturesEnabled(weakOv, NO);
            }
        });
    }
}

static void hook_setEditing(id self, SEL _cmd, BOOL editing) {
    gCCFixIsEditing = editing;
    gCCFixActiveModulePanGR = nil;
    gCCFixActiveResizePanGR = nil;
    ccfix_healCCAsterStuckFlags(YES);
    if (orig_setEditing) {
        orig_setEditing(self, _cmd, editing);
    }
    BOOL actualEditing = ccfix_isEditingNow();
    gCCFixIsEditing = actualEditing;
    UIViewController *ov = gCCFixOverlay;
    ccfix_syncEditShield(ov, actualEditing);
    ccfix_setDismissalGesturesEnabled(ov, !actualEditing);
    ccfix_syncAllSlidersForEditing(ov, actualEditing);
    if (!actualEditing) {
        ccfix_hideAllModuleEditBlockers(ov);
    } else {
        __weak UIViewController *weakOv = ov;
        dispatch_async(dispatch_get_main_queue(), ^{
            if (ccfix_isEditingNow()) {
                ccfix_syncEditShield(weakOv, YES);
                ccfix_setDismissalGesturesEnabled(weakOv, NO);
            }
        });
    }
}

static void hook_dismissEditing(id self, SEL _cmd) {
    gCCFixIsEditing = NO;
    gCCFixActiveModulePanGR = nil;
    gCCFixActiveResizePanGR = nil;
    ccfix_healCCAsterStuckFlags(YES);
    if (orig_dismissEditing) {
        orig_dismissEditing(self, _cmd);
    }
    gCCFixIsEditing = ccfix_isEditingNow();
    UIViewController *ov = gCCFixOverlay;
    ccfix_syncEditShield(ov, gCCFixIsEditing);
    ccfix_setDismissalGesturesEnabled(ov, !gCCFixIsEditing);
    ccfix_syncAllSlidersForEditing(ov, gCCFixIsEditing);
    if (!gCCFixIsEditing) {
        ccfix_hideAllModuleEditBlockers(ov);
    }
}

static void hook_ccDidChangeState(id self, SEL _cmd, id ccVC, NSUInteger state) {
    if (state == 1 || state == 2) {
        gCCFixCCLastOpenTime = CACurrentMediaTime();
    }
    if (orig_ccDidChangeState) {
        orig_ccDidChangeState(self, _cmd, ccVC, state);
    }
    if (state == 0) {
        /* Control Center fully dismissed: guarantee zero stuck edit/expand/gesture flags */
        gCCFixIsEditing = NO;
        gCCFixActiveModulePanGR = nil;
        gCCFixActiveResizePanGR = nil;
        gCCFixInFlexibleResize = NO;
        gCCFixConnectivityModalExpanded = NO;
        gCCFixNowPlayingModalExpanded = NO;
        ccfix_healCCAsterStuckFlags(YES);
        if (gCCFixCCAsterVerified) {
            *(uint8_t *)(gCCFixCCAsterBase + 0xa3350) = 0;
        }
        if (gCCFixPowerOverlay || gCCFixPowerWindow) {
            [gCCFixPowerOverlay removeFromSuperview];
            gCCFixPowerOverlay = nil;
            gCCFixPowerWindow.hidden = YES;
            gCCFixPowerWindow = nil;
        }
        ccfix_syncEditShield(gCCFixOverlay, NO);
        ccfix_setDismissalGesturesEnabled(gCCFixOverlay, YES);
        ccfix_hideAllModuleEditBlockers(gCCFixOverlay);
        ccfix_syncAllSlidersForEditing(gCCFixOverlay, NO);
    }
}

static void hook_applyEditingToModule(id self, SEL _cmd, UIViewController *moduleVC, BOOL editing) {
    NSString *fullId = ccfix_moduleIdentifier(moduleVC);
    if (editing && fullId.length) {
        ccfix_ensureBaseSizeInCCAster(fullId);
    }
    if (orig_applyEditingToModule) {
        orig_applyEditingToModule(self, _cmd, moduleVC, editing);
    }
    BOOL effectiveEditing = editing && ccfix_isEditingNow();
    if (moduleVC.isViewLoaded && moduleVC.view) {
        ccfix_setModuleEditBlockersHidden(moduleVC.view, !effectiveEditing, 0);
        if (effectiveEditing) {
            UIView *host = moduleVC.view.superview;
            if (host) {
                for (UIView *sub in host.subviews) {
                    if ((sub.tag == kCCFixRemoveButtonTag || sub.tag == kCCFixResizeButtonTag) && !sub.hidden) {
                        sub.userInteractionEnabled = YES;
                    }
                }
            }
        }
    }
    NSString *base = ccfix_baseIdentifier(fullId);
    if ([base isEqualToString:kCCFixDisplayID] || [base isEqualToString:kCCFixAudioID]) {
        ccfix_setSlidersInteractive(moduleVC.view, !effectiveEditing, 0);
    }
}

static void hook_resizePanned(id self, SEL _cmd, UIGestureRecognizer *gesture) {
    UIGestureRecognizerState st = gesture.state;
    if (st == UIGestureRecognizerStateBegan) {
        gCCFixActiveResizePanGR = nil;
        ccfix_healCCAsterStuckFlags(YES);
        gCCFixActiveResizePanGR = gesture;
    } else if (st == UIGestureRecognizerStateChanged) {
        gCCFixActiveResizePanGR = gesture;
    }
    if (orig_resizePanned) {
        orig_resizePanned(self, _cmd, gesture);
    }
    if (st == UIGestureRecognizerStateEnded ||
        st == UIGestureRecognizerStateCancelled ||
        st == UIGestureRecognizerStateFailed) {
        if (gCCFixActiveResizePanGR == gesture) gCCFixActiveResizePanGR = nil;
        ccfix_healCCAsterStuckFlags(NO);
    }
}

static BOOL hook_shouldReceiveTouch(id self, SEL _cmd, UIGestureRecognizer *gesture, UITouch *touch) {
    if (gCCFixPowerOverlay && !gCCFixPowerOverlay.hidden && gCCFixPowerOverlay.alpha > 0.01) {
        return NO;
    }
    BOOL editingNow = ccfix_isEditingNow();
    gCCFixIsEditing = editingNow;
    if (editingNow && touch) {
        if (!ccfix_isGestureLive(gCCFixActiveModulePanGR) &&
            !ccfix_isGestureLive(gCCFixActiveResizePanGR)) {
            ccfix_healCCAsterStuckFlags(YES);
        }
        ccfix_syncEditShield(gCCFixOverlay, YES);
        if (gesture.view && gesture.view.tag == kCCFixResizeButtonTag) {
            return YES;
        }
        UIViewController *ov = gCCFixOverlay;
        if (ov.view) {
            CGPoint pt = [touch locationInView:ov.view];
            BOOL inSlider = (touch.view && ccfix_viewIsInsideSliderModule(touch.view)) ||
                            ccfix_pointIsInsideSliderModule(pt, ov);
            if (inSlider) {
                if ([gesture isKindOfClass:[UIPanGestureRecognizer class]] && gesture.view == ov.view) {
                    /* Block CCAster's editDismissPanned when dragging a Brightness/Volume slider tile */
                    return NO;
                }
                if ([gesture isKindOfClass:[UILongPressGestureRecognizer class]]) {
                    BOOL hitsChrome = (orig_pointHitsEditChrome && orig_pointHitsEditChrome(self, @selector(pointHitsEditChrome:overlay:generous:), pt, ov, NO)) ||
                                      (ccfix_resizeButtonForOverlayPoint(pt, ov) != nil);
                    UIButton *remBtn = ccfix_findRemoveButtonAtPoint(pt, ov);
                    if (!hitsChrome && !remBtn) {
                        return YES;
                    }
                }
            }
        }
    }
    return orig_shouldReceiveTouch ? orig_shouldReceiveTouch(self, _cmd, gesture, touch) : YES;
}

static UIView *hook_snapshotAfterUpdates(UIView *self, SEL _cmd, BOOL afterUpdates) {
    if (gCCFixInModulePanBegan && afterUpdates && [NSThread isMainThread]) {
        return orig_snapshotAfterUpdates(self, _cmd, NO);
    }
    return orig_snapshotAfterUpdates(self, _cmd, afterUpdates);
}

static void hook_modulePanned(id self, SEL _cmd, UIGestureRecognizer *gesture) {
    UIGestureRecognizerState st = gesture.state;
    if (st == UIGestureRecognizerStateBegan) {
        gCCFixActiveModulePanGR = nil;
        ccfix_healCCAsterStuckFlags(YES);
        gCCFixActiveModulePanGR = gesture;
        UIViewController *overlay = gCCFixOverlay;
        NSUInteger beforeCount = overlay.view ? overlay.view.subviews.count : 0;
        gCCFixInModulePanBegan = YES;
        if (orig_modulePanned) {
            orig_modulePanned(self, _cmd, gesture);
        }
        gCCFixInModulePanBegan = NO;
        if (overlay.view && overlay.view.subviews.count > beforeCount) {
            UIView *proxy = overlay.view.subviews.lastObject;
            if (proxy && !proxy.userInteractionEnabled && proxy.layer.cornerRadius > 1.0) {
                ccfix_stripBlurEffectsInProxy(proxy, 0);
                proxy.layer.shouldRasterize = YES;
                proxy.layer.rasterizationScale = UIScreen.mainScreen.scale;
            }
        }
        return;
    }
    if (st == UIGestureRecognizerStateChanged) {
        gCCFixActiveModulePanGR = gesture;
    }
    if (orig_modulePanned) {
        orig_modulePanned(self, _cmd, gesture);
    }
    if (st == UIGestureRecognizerStateEnded ||
        st == UIGestureRecognizerStateCancelled ||
        st == UIGestureRecognizerStateFailed) {
        if (gCCFixActiveModulePanGR == gesture) gCCFixActiveModulePanGR = nil;
        ccfix_healCCAsterStuckFlags(NO);
    }
}

static BOOL hook_pointHitsEditChrome(id self, SEL _cmd, CGPoint point, UIViewController *overlay, BOOL generous) {
    if (orig_pointHitsEditChrome && orig_pointHitsEditChrome(self, _cmd, point, overlay, generous)) {
        return YES;
    }
    UIViewController *ov = overlay ?: gCCFixOverlay;
    return ccfix_resizeButtonForOverlayPoint(point, ov) != nil;
}

static BOOL hook_hitBtnPointInside(UIButton *self, SEL _cmd, CGPoint point, UIEvent *event) {
    if (self.tag == kCCFixResizeButtonTag) {
        if (self.hidden || !self.userInteractionEnabled || self.alpha <= 0.01) return NO;
        UIView *sv = self.superview;
        BOOL small = sv ? (MIN(CGRectGetWidth(sv.bounds), CGRectGetHeight(sv.bounds)) < 100.0) : YES;
        if (CGRectContainsPoint(ccfix_resizeHitRect(self.bounds, small), point)) {
            return YES;
        }
    }
    return orig_hitBtnPointInside ? orig_hitBtnPointInside(self, _cmd, point, event) : NO;
}

static UIView *hook_shieldHitTest(UIView *self, SEL _cmd, CGPoint point, UIEvent *event) {
    if (!self.hidden && self.userInteractionEnabled && self.alpha > 0.01) {
        UIViewController *ov = gCCFixOverlay;
        if (ov.view && self.superview == ov.view) {
            CGPoint ovPt = [self convertPoint:point toView:ov.view];
            UIButton *resize = ccfix_resizeButtonForOverlayPoint(ovPt, ov);
            if (resize) return resize;
        }
    }
    return orig_shieldHitTest ? orig_shieldHitTest(self, _cmd, point, event) : nil;
}

static void hook_shieldSetUIE(UIView *self, SEL _cmd, BOOL enabled) {
    if (!enabled && ccfix_isEditingNow()) {
        enabled = YES;
    }
    if (orig_shieldSetUIE) {
        orig_shieldSetUIE(self, _cmd, enabled);
    }
}

/* ---- Hook installation ---- */

static BOOL ccfix_swizzle(Class cls, const char *selName, IMP newImp, IMP *outOrig) {
    if (!cls) return NO;
    SEL sel = sel_registerName(selName);
    Method m = class_getInstanceMethod(cls, sel);
    if (!m) return NO;
    IMP orig = method_getImplementation(m);
    const char *types = method_getTypeEncoding(m);
    if (outOrig) *outOrig = orig;
    /* Add on `cls` directly if inherited, so we NEVER overwrite a superclass IMP. */
    if (class_addMethod(cls, sel, newImp, types)) {
        return YES;
    }
    method_setImplementation(m, newImp);
    return orig != NULL;
}

static void ccfix_tryInstallLateClassHooks(void) {
    if (!gCCFixMRUHooked) {
        Class mruCls = NSClassFromString(@"MRUNowPlayingView");
        if (mruCls && ccfix_swizzle(mruCls, "layoutSubviews", (IMP)hook_mruLayoutSubviews, (IMP *)&orig_mruLayoutSubviews)) {
            gCCFixMRUHooked = YES;
        }
    }
    if (!gCCFixMRUHeaderHooked) {
        Class hdrCls = NSClassFromString(@"MRUNowPlayingHeaderView");
        if (hdrCls && ccfix_swizzle(hdrCls, "layoutSubviews", (IMP)hook_mruHeaderLayoutSubviews, (IMP *)&orig_mruHeaderLayoutSubviews)) {
            gCCFixMRUHeaderHooked = YES;
        }
    }
    if (!gCCFixMRULabelHooked) {
        Class lblCls = NSClassFromString(@"MRUNowPlayingLabelView");
        if (lblCls && ccfix_swizzle(lblCls, "layoutSubviews", (IMP)hook_mruLabelLayoutSubviews, (IMP *)&orig_mruLabelLayoutSubviews)) {
            gCCFixMRULabelHooked = YES;
        }
    }
    if (!gCCFixMRUCCViewHooked) {
        Class mruCCCls = NSClassFromString(@"MRUControlCenterView");
        if (mruCCCls && ccfix_swizzle(mruCCCls, "layoutSubviews", (IMP)hook_mruCCViewLayoutSubviews, (IMP *)&orig_mruCCViewLayoutSubviews)) {
            gCCFixMRUCCViewHooked = YES;
        }
    }
    if (!gCCFixConnHooked) {
        Class connCls = NSClassFromString(@"CCUIConnectivityModuleViewController");
        if (connCls && ccfix_swizzle(connCls, "viewDidLayoutSubviews", (IMP)hook_connViewDidLayout, (IMP *)&orig_connViewDidLayout)) {
            gCCFixConnHooked = YES;
        }
    }
    if (!gCCFixSlidersHooked) {
        Class baseSld = NSClassFromString(@"CCUIBaseSliderView");
        if (baseSld) {
            ccfix_swizzle(baseSld, "hitTest:withEvent:", (IMP)hook_baseSliderHitTest, (IMP *)&orig_baseSliderHitTest);
            ccfix_swizzle(baseSld, "pointInside:withEvent:", (IMP)hook_baseSliderPointInside, (IMP *)&orig_baseSliderPointInside);
            ccfix_swizzle(baseSld, "beginTrackingWithTouch:withEvent:", (IMP)hook_baseSliderBeginTrack, (IMP *)&orig_baseSliderBeginTrack);
            ccfix_swizzle(baseSld, "continueTrackingWithTouch:withEvent:", (IMP)hook_baseSliderContTrack, (IMP *)&orig_baseSliderContTrack);
            gCCFixSlidersHooked = YES;
        }
        Class contSld = NSClassFromString(@"CCUIContinuousSliderView");
        if (contSld) {
            ccfix_swizzle(contSld, "hitTest:withEvent:", (IMP)hook_contSliderHitTest, (IMP *)&orig_contSliderHitTest);
        }
        Class mruSld = NSClassFromString(@"MRUContinuousSliderView");
        if (mruSld) {
            ccfix_swizzle(mruSld, "hitTest:withEvent:", (IMP)hook_mruSliderHitTest, (IMP *)&orig_mruSliderHitTest);
        }
    }
    if (!gCCFixOverlayCloseHooked) {
        Class ovCls = NSClassFromString(@"CCUIModularControlCenterOverlayViewController");
        if (ovCls) {
            ccfix_swizzle(ovCls, "moduleCollectionViewController:willOpenExpandedModule:", (IMP)hook_willOpenExpanded, (IMP *)&orig_willOpenExpanded);
            ccfix_swizzle(ovCls, "moduleCollectionViewController:didCloseExpandedModule:", (IMP)hook_didCloseExpanded, (IMP *)&orig_didCloseExpanded);
            gCCFixOverlayCloseHooked = YES;
        }
    }
    if (!gCCFixDismissBypassHooked) {
        Class collCls = NSClassFromString(@"CCUIModuleCollectionViewController");
        Class contPresCls = NSClassFromString(@"CCUIContentModuleContainerPresentationController");
        Class detPresCls = NSClassFromString(@"CCUIContentModuleDetailPresentationController");
        if (collCls && contPresCls) {
            ccfix_swizzle(collCls, "contentModuleContainerViewController:willCloseExpandedModule:", (IMP)hook_collectionWillCloseExpanded, (IMP *)&orig_collectionWillCloseExpanded);
            ccfix_swizzle(contPresCls, "presentationTransitionWillBegin", (IMP)hook_containerPresWillBegin, (IMP *)&orig_containerPresWillBegin);
            ccfix_swizzle(contPresCls, "dismissalTransitionWillBegin", (IMP)hook_containerPresDismissWillBegin, (IMP *)&orig_containerPresDismissWillBegin);
            if (detPresCls) {
                ccfix_swizzle(detPresCls, "presentationTransitionWillBegin", (IMP)hook_detailPresWillBegin, (IMP *)&orig_detailPresWillBegin);
            }
            gCCFixDismissBypassHooked = YES;
        }
    }
    if (!gCCFixFixedModulesHooked) {
        Class provCls = NSClassFromString(@"CCSModuleSettingsProvider");
        if (provCls && ccfix_swizzle(provCls, "orderedFixedModuleIdentifiers", (IMP)hook_orderedFixedIds, (IMP *)&orig_orderedFixedIds)) {
            ccfix_swizzle(provCls, "orderedUserEnabledFixedModuleIdentifiers", (IMP)hook_orderedUserEnabledFixedIds, (IMP *)&orig_orderedUserEnabledFixedIds);
            gCCFixFixedModulesHooked = YES;
        }
    }
    if (!gCCFixCCStateHooked) {
        Class sbCCCls = NSClassFromString(@"SBControlCenterController");
        if (sbCCCls && ccfix_swizzle(sbCCCls, "controlCenterViewController:didChangePresentationState:", (IMP)hook_ccDidChangeState, (IMP *)&orig_ccDidChangeState)) {
            gCCFixCCStateHooked = YES;
        }
    }
}

static void ccfix_tryInstall(void) {
    if (gCCFixInstalled) return;
    Class coordCls = NSClassFromString(@"CCAsterCoordinator");
    if (!coordCls) return;
    gCCFixInstalled = YES;
    ccfix_loadHiddenFixedModules();

    ccfix_swizzle(coordCls, "installOnOverlay:", (IMP)hook_installOnOverlay, (IMP *)&orig_installOnOverlay);
    ccfix_swizzle(coordCls, "installQuickAccessHostOnOverlay:", (IMP)hook_installQuickAccess, (IMP *)&orig_installQuickAccess);
    ccfix_swizzle(coordCls, "ignoreTap:", (IMP)hook_ignoreTap, (IMP *)&orig_ignoreTap);
    ccfix_swizzle(coordCls, "powerHeld:", (IMP)hook_powerHeld, (IMP *)&orig_powerHeld);
    ccfix_swizzle(coordCls, "removeButtonAtPoint:overlay:", (IMP)hook_removeButtonAtPoint, (IMP *)&orig_removeButtonAtPoint);
    ccfix_swizzle(coordCls, "removeTapped:", (IMP)hook_removeTapped, (IMP *)&orig_removeTapped);
    ccfix_swizzle(coordCls, "addModuleIdentifierToControlCenter:", (IMP)hook_addModuleToCC, (IMP *)&orig_addModuleToCC);
    ccfix_swizzle(coordCls, "beginPresentationPanDiscoveryForOverlay:controller:", (IMP)hook_beginPresPanDiscovery, (IMP *)&orig_beginPresPanDiscovery);
    ccfix_swizzle(coordCls, "presentationPanDisplayLinkFired:", (IMP)hook_presPanLinkFired, (IMP *)&orig_presPanLinkFired);
    ccfix_swizzle(coordCls, "presentationPanDiscoveryDisplayLinkFired:", (IMP)hook_presPanDiscoveryLinkFired, (IMP *)&orig_presPanDiscoveryLinkFired);
    ccfix_swizzle(coordCls, "pagePanned:", (IMP)hook_pagePanned, (IMP *)&orig_pagePanned);
    ccfix_swizzle(coordCls, "resizePanned:", (IMP)hook_resizePanned, (IMP *)&orig_resizePanned);
    ccfix_swizzle(coordCls, "modulePanned:", (IMP)hook_modulePanned, (IMP *)&orig_modulePanned);
    ccfix_swizzle(coordCls, "pointHitsEditChrome:overlay:generous:", (IMP)hook_pointHitsEditChrome, (IMP *)&orig_pointHitsEditChrome);
    ccfix_swizzle(coordCls, "moduleIdentifierSupportsResizing:", (IMP)hook_supportsResizing, (IMP *)&orig_supportsResizing);
    ccfix_swizzle(coordCls, "resizeCandidateForIdentifier:base:start:translation:", (IMP)hook_resizeCandidate, (IMP *)&orig_resizeCandidate);
    ccfix_swizzle(coordCls, "liveResizeFrameForIdentifier:base:startSize:startFrame:translation:", (IMP)hook_liveResizeFrame, (IMP *)&orig_liveResizeFrame);
    ccfix_swizzle(coordCls, "applyGridResizeForIdentifier:size:overlay:", (IMP)hook_applyGridResize, (IMP *)&orig_applyGridResize);
    ccfix_swizzle(coordCls, "setEditPresentation:forOverlay:animated:", (IMP)hook_setEditPresentation, (IMP *)&orig_setEditPresentation);
    ccfix_swizzle(coordCls, "setEditing:", (IMP)hook_setEditing, (IMP *)&orig_setEditing);
    ccfix_swizzle(coordCls, "dismissEditingImmediately", (IMP)hook_dismissEditing, (IMP *)&orig_dismissEditing);
    ccfix_swizzle(coordCls, "applyEditingToModule:editing:", (IMP)hook_applyEditingToModule, (IMP *)&orig_applyEditingToModule);
    ccfix_swizzle(coordCls, "gestureRecognizer:shouldReceiveTouch:", (IMP)hook_shouldReceiveTouch, (IMP *)&orig_shouldReceiveTouch);

    Class hitBtnCls = NSClassFromString(@"CCAExpandedHitButton");
    if (hitBtnCls) {
        ccfix_swizzle(hitBtnCls, "pointInside:withEvent:", (IMP)hook_hitBtnPointInside, (IMP *)&orig_hitBtnPointInside);
    }
    Class shieldCls = NSClassFromString(@"CCAEditTouchShield");
    if (shieldCls) {
        ccfix_swizzle(shieldCls, "hitTest:withEvent:", (IMP)hook_shieldHitTest, (IMP *)&orig_shieldHitTest);
        ccfix_swizzle(shieldCls, "setUserInteractionEnabled:", (IMP)hook_shieldSetUIE, (IMP *)&orig_shieldSetUIE);
    }
    ccfix_swizzle([UIView class], "snapshotViewAfterScreenUpdates:", (IMP)hook_snapshotAfterUpdates, (IMP *)&orig_snapshotAfterUpdates);

    ccfix_tryInstallLateClassHooks();
}

__attribute__((constructor))
static void hakios_ccfix_init(void) {
    @autoreleasepool {
        ccfix_tryInstall();
        if (!gCCFixInstalled) {
            dispatch_async(dispatch_get_main_queue(), ^{
                ccfix_tryInstall();
            });
        }
    }
}
