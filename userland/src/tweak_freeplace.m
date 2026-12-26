/*
 * HakiosFreePlace.dylib — iOS 18-style Free Placement Icons & Widgets for HakiOS (iOS 16.5).
 *
 * Uses invisible, auto-managed SBLeafIcon spacers (HakiosSpacerIcon) inside Home Screen
 * SBIconListModel pages so 1x1 app icons and 2x2/4x2/4x4 widgets can be placed freely at
 * any grid coordinate without collapsing to top-left.
 *
 * Persistence is isolated in /private/var/mobile/Library/Preferences/com.hakios.freeplace.plist;
 * spacers are stripped from SBIconStateArchiver output so stock IconState.plist remains clean.
 *
 * Kill-switch: boot-arg "freeplace=0" or preference key "Enabled" = NO.
 */

#import <Foundation/Foundation.h>
#import <UIKit/UIKit.h>
#import <CoreGraphics/CoreGraphics.h>
#import <objc/runtime.h>
#import <objc/message.h>
#include <sys/sysctl.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static void
fp_log(const char *fmt, ...)
{
	char buf[512];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n <= 0) {
		return;
	}
	size_t len = (size_t)(n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1);
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		(void)write(fd, buf, len);
		close(fd);
	}
	(void)sysctlbyname("kern.hakios.host_keep", NULL, NULL, buf, len);
}

static NSString *const kHakiosSpacerPrefix = @"com.hakios.spacer.";
static NSString *const kHakiosFreePlacePrefs = @"/private/var/mobile/Library/Preferences/com.hakios.freeplace.plist";

typedef struct {
	unsigned short columns;
	unsigned short rows;
} SBHIconGridSize;

typedef struct {
	long long column;
	long long row;
} SBIconCoordinate;

typedef struct {
	CGSize size;
	double scale;
	double continuousCornerRadius;
} SBIconImageInfo;

static Class g_spacer_cls = Nil;
static BOOL g_enabled = YES;
static BOOL g_editing = NO;
static BOOL g_rehydrated = NO;
static NSInteger g_mutating = 0;
static NSUInteger g_spacer_seq = 0;
static UIImage *g_transparent_icon = nil;

/* ---------------- helpers ---------------- */

static BOOL
bootarg_has_flag(const char *flag)
{
	char args[1024] = "";
	size_t sz = sizeof(args) - 1;
	if (sysctlbyname("kern.bootargs", args, &sz, NULL, 0) != 0) {
		return NO;
	}
	args[sz] = '\0';
	size_t flen = strlen(flag);
	const char *p = strstr(args, flag);
	while (p != NULL) {
		BOOL left_ok = (p == args || p[-1] == ' ' || p[-1] == '\t');
		BOOL right_ok = (p[flen] == '\0' || p[flen] == ' ' || p[flen] == '\t');
		if (left_ok && right_ok) {
			return YES;
		}
		p = strstr(p + flen, flag);
	}
	return NO;
}

static BOOL
is_spacer_icon(id icon)
{
	if (icon == nil || g_spacer_cls == Nil) {
		return NO;
	}
	return [icon isKindOfClass:g_spacer_cls];
}

static BOOL
is_placeholder_icon(id icon)
{
	if (icon == nil) {
		return NO;
	}
	SEL sel = @selector(isPlaceholder);
	if ([icon respondsToSelector:sel]) {
		return ((BOOL (*)(id, SEL))objc_msgSend)(icon, sel);
	}
	return NO;
}

static id
make_spacer_icon(void)
{
	if (g_spacer_cls == Nil) {
		return nil;
	}
	NSString *ident = [NSString stringWithFormat:@"%@%lu", kHakiosSpacerPrefix, (unsigned long)(++g_spacer_seq)];
	id obj = [g_spacer_cls alloc];
	SEL initSel = sel_registerName("initWithLeafIdentifier:");
	if ([obj respondsToSelector:initSel]) {
		return ((id (*)(id, SEL, id))objc_msgSend)(obj, initSel, ident);
	}
	SEL initAppSel = sel_registerName("initWithLeafIdentifier:applicationBundleID:");
	if ([obj respondsToSelector:initAppSel]) {
		return ((id (*)(id, SEL, id, id))objc_msgSend)(obj, initAppSel, ident, nil);
	}
	return nil;
}

static UIImage *
transparent_icon_image(void)
{
	if (g_transparent_icon != nil) {
		return g_transparent_icon;
	}
	CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
	CGContextRef ctx = CGBitmapContextCreate(NULL, 1, 1, 8, 4, cs,
	    kCGImageAlphaPremultipliedLast | kCGBitmapByteOrder32Big);
	CGColorSpaceRelease(cs);
	if (ctx != NULL) {
		CGImageRef cg = CGBitmapContextCreateImage(ctx);
		CGContextRelease(ctx);
		if (cg != NULL) {
			g_transparent_icon = [UIImage imageWithCGImage:cg scale:1.0 orientation:UIImageOrientationUp];
			CGImageRelease(cg);
		}
	}
	return g_transparent_icon;
}

static BOOL
is_homescreen_list(id list)
{
	if (list == nil) {
		return NO;
	}
	SEL maxSel = sel_registerName("maxNumberOfIcons");
	if (![list respondsToSelector:maxSel]) {
		return NO;
	}
	NSUInteger maxIcons = ((NSUInteger (*)(id, SEL))objc_msgSend)(list, maxSel);
	if (maxIcons < 16) {
		/* Exclude 4-icon Dock and compact system lists */
		return NO;
	}
	SEL folderSel = sel_registerName("folder");
	if (![list respondsToSelector:folderSel]) {
		return NO;
	}
	id folder = ((id (*)(id, SEL))objc_msgSend)(list, folderSel);
	if (folder == nil) {
		return NO;
	}
	SEL rootSel = sel_registerName("isRootFolder");
	if (![folder respondsToSelector:rootSel] || !((BOOL (*)(id, SEL))objc_msgSend)(folder, rootSel)) {
		return NO;
	}
	SEL listsSel = sel_registerName("lists");
	if ([folder respondsToSelector:listsSel]) {
		NSArray *lists = ((NSArray *(*)(id, SEL))objc_msgSend)(folder, listsSel);
		if ([lists isKindOfClass:[NSArray class]] && ![lists containsObject:list]) {
			/* Exclude dock, todayList, ignoredList */
			return NO;
		}
	}
	return YES;
}

static NSArray *
list_icons(id list)
{
	SEL sel = sel_registerName("icons");
	if (list != nil && [list respondsToSelector:sel]) {
		id arr = ((id (*)(id, SEL))objc_msgSend)(list, sel);
		if ([arr isKindOfClass:[NSArray class]]) {
			return (NSArray *)arr;
		}
	}
	return nil;
}

static NSUInteger
list_used_slots(id list)
{
	SEL sel = sel_registerName("numberOfUsedSlots");
	if (list != nil && [list respondsToSelector:sel]) {
		return ((NSUInteger (*)(id, SEL))objc_msgSend)(list, sel);
	}
	return list_icons(list).count;
}

static NSUInteger
list_max_icons(id list)
{
	SEL sel = sel_registerName("maxNumberOfIcons");
	if (list != nil && [list respondsToSelector:sel]) {
		return ((NSUInteger (*)(id, SEL))objc_msgSend)(list, sel);
	}
	return 24;
}

static NSUInteger
list_spacer_count(id list)
{
	NSArray *icons = list_icons(list);
	NSUInteger count = 0;
	for (id icon in icons) {
		if (is_spacer_icon(icon)) {
			count++;
		}
	}
	return count;
}

static NSUInteger
slots_for_icon(id list, id icon)
{
	if (icon == nil || is_spacer_icon(icon)) {
		return 1;
	}
	SEL gscSel = sel_registerName("gridSizeClass");
	SEL gsForSel = sel_registerName("gridSizeForGridSizeClass:");
	if ([icon respondsToSelector:gscSel] && list != nil && [list respondsToSelector:gsForSel]) {
		NSUInteger cls = ((NSUInteger (*)(id, SEL))objc_msgSend)(icon, gscSel);
		SBHIconGridSize gs = ((SBHIconGridSize (*)(id, SEL, NSUInteger))objc_msgSend)(list, gsForSel, cls);
		NSUInteger cells = (NSUInteger)gs.columns * (NSUInteger)gs.rows;
		if (cells >= 1 && cells <= 32) {
			return cells;
		}
	}
	return 1;
}

/* Forward declarations of original SBIconListModel IMPs used by internal helpers */
static id (*orig_list_insert_idx)(id, SEL, id, NSUInteger, NSUInteger);
static BOOL (*orig_list_add_opts)(id, SEL, id, NSUInteger);
static void (*orig_list_remove_icon_opts)(id, SEL, id, NSUInteger);
static void (*orig_list_remove_idx_opts)(id, SEL, NSUInteger, NSUInteger);

static void
raw_append_spacer(id list)
{
	id sp = make_spacer_icon();
	if (sp == nil) {
		return;
	}
	g_mutating++;
	if (orig_list_add_opts) {
		orig_list_add_opts(list, sel_registerName("addIcon:options:"), sp, 0);
	} else {
		SEL addSel = sel_registerName("addIcon:");
		if ([list respondsToSelector:addSel]) {
			((void (*)(id, SEL, id))objc_msgSend)(list, addSel, sp);
		}
	}
	g_mutating--;
}

static void
raw_insert_spacer_at(id list, NSUInteger idx)
{
	id sp = make_spacer_icon();
	if (sp == nil) {
		return;
	}
	NSUInteger cnt = list_icons(list).count;
	if (idx > cnt) {
		idx = cnt;
	}
	g_mutating++;
	if (orig_list_insert_idx) {
		orig_list_insert_idx(list, sel_registerName("insertIcon:atIndex:options:"), sp, idx, 0);
	} else if (orig_list_add_opts) {
		orig_list_add_opts(list, sel_registerName("addIcon:options:"), sp, 0);
	}
	g_mutating--;
}

static void
raw_remove_at(id list, NSUInteger idx)
{
	NSArray *icons = list_icons(list);
	if (idx >= icons.count) {
		return;
	}
	id icon = icons[idx];
	g_mutating++;
	if (orig_list_remove_idx_opts) {
		orig_list_remove_idx_opts(list, sel_registerName("removeIconAtIndex:options:"), idx, 0);
	} else if (orig_list_remove_icon_opts) {
		orig_list_remove_icon_opts(list, sel_registerName("removeIcon:options:"), icon, 0);
	} else {
		SEL remSel = sel_registerName("removeIcon:");
		if ([list respondsToSelector:remSel]) {
			((void (*)(id, SEL, id))objc_msgSend)(list, remSel, icon);
		}
	}
	g_mutating--;
}

static void
pad_list_for_editing(id list)
{
	if (!is_homescreen_list(list)) {
		return;
	}
	NSUInteger maxSlots = list_max_icons(list);
	NSUInteger guard = 0;
	while (list_used_slots(list) < maxSlots && guard++ < 64) {
		raw_append_spacer(list);
	}
}

static void
trim_trailing_spacers(id list)
{
	if (!is_homescreen_list(list)) {
		return;
	}
	NSUInteger guard = 0;
	while (guard++ < 64) {
		NSArray *icons = list_icons(list);
		if (icons.count == 0) {
			break;
		}
		if (!is_spacer_icon(icons.lastObject)) {
			break;
		}
		raw_remove_at(list, icons.count - 1);
	}
}

static void
cleanup_folder_after_editing(id rootFolder)
{
	if (rootFolder == nil) {
		return;
	}
	SEL listsSel = sel_registerName("lists");
	if (![rootFolder respondsToSelector:listsSel]) {
		return;
	}
	NSArray *lists = [((NSArray *(*)(id, SEL))objc_msgSend)(rootFolder, listsSel) copy];
	for (id list in lists) {
		trim_trailing_spacers(list);
	}
	/* Remove spacer-only ghost pages (always keeping at least 1 page) */
	SEL remListSel = sel_registerName("removeList:");
	if ([rootFolder respondsToSelector:remListSel]) {
		NSArray *cur = [((NSArray *(*)(id, SEL))objc_msgSend)(rootFolder, listsSel) copy];
		NSUInteger remaining = cur.count;
		for (NSInteger i = (NSInteger)cur.count - 1; i >= 0 && remaining > 1; i--) {
			id list = cur[(NSUInteger)i];
			if (list_icons(list).count == 0) {
				g_mutating++;
				((void (*)(id, SEL, id))objc_msgSend)(rootFolder, remListSel, list);
				g_mutating--;
				remaining--;
			}
		}
	}
}

/* ---------------- persistence ---------------- */

static void
save_freeplace_state(id rootFolder)
{
	if (!g_rehydrated || rootFolder == nil) {
		return;
	}
	SEL listsSel = sel_registerName("lists");
	if (![rootFolder respondsToSelector:listsSel]) {
		return;
	}
	NSArray *lists = ((NSArray *(*)(id, SEL))objc_msgSend)(rootFolder, listsSel);
	if (![lists isKindOfClass:[NSArray class]]) {
		return;
	}

	NSMutableArray *pages = [NSMutableArray arrayWithCapacity:lists.count];
	for (id list in lists) {
		NSArray *icons = list_icons(list);
		/* Only record spacers strictly before the last non-spacer icon on each page */
		NSInteger lastReal = -1;
		for (NSInteger i = (NSInteger)icons.count - 1; i >= 0; i--) {
			if (!is_spacer_icon(icons[(NSUInteger)i])) {
				lastReal = i;
				break;
			}
		}
		NSMutableArray *indices = [NSMutableArray array];
		for (NSInteger i = 0; i < lastReal; i++) {
			if (is_spacer_icon(icons[(NSUInteger)i])) {
				[indices addObject:@(i)];
			}
		}
		[pages addObject:indices];
	}

	NSDictionary *existing = [NSDictionary dictionaryWithContentsOfFile:kHakiosFreePlacePrefs];
	BOOL enabledPref = YES;
	if ([existing isKindOfClass:[NSDictionary class]] && existing[@"Enabled"] != nil) {
		enabledPref = [existing[@"Enabled"] boolValue];
	}
	NSDictionary *payload = @{
		@"Version": @1,
		@"Enabled": @(enabledPref),
		@"Pages": pages,
	};
	[payload writeToFile:kHakiosFreePlacePrefs atomically:YES];
}

static void
rehydrate_freeplace_state(id rootFolder)
{
	if (!g_enabled || rootFolder == nil) {
		return;
	}
	if (g_rehydrated) {
		return;
	}
	SEL listsSel = sel_registerName("lists");
	if (![rootFolder respondsToSelector:listsSel]) {
		return;
	}
	NSArray *lists = ((NSArray *(*)(id, SEL))objc_msgSend)(rootFolder, listsSel);
	if (![lists isKindOfClass:[NSArray class]] || lists.count == 0) {
		return;
	}

	NSDictionary *saved = [NSDictionary dictionaryWithContentsOfFile:kHakiosFreePlacePrefs];
	if (![saved isKindOfClass:[NSDictionary class]]) {
		g_rehydrated = YES;
		return;
	}
	if (saved[@"Enabled"] != nil && ![saved[@"Enabled"] boolValue]) {
		g_rehydrated = YES;
		return;
	}
	NSArray *pages = saved[@"Pages"];
	if (![pages isKindOfClass:[NSArray class]]) {
		g_rehydrated = YES;
		return;
	}
	/* If saved layout has spacers, wait until at least one Home Screen page is populated
	 * so an early pre-layout call cannot flip g_rehydrated and clobber saved preferences. */
	BOOL hasSavedSpacers = NO;
	for (id arr in pages) {
		if ([arr isKindOfClass:[NSArray class]] && [(NSArray *)arr count] > 0) {
			hasSavedSpacers = YES;
			break;
		}
	}
	if (hasSavedSpacers) {
		BOOL anyPopulated = NO;
		for (id list in lists) {
			if (is_homescreen_list(list) && list_icons(list).count > 0) {
				anyPopulated = YES;
				break;
			}
		}
		if (!anyPopulated) {
			return;
		}
	}
	g_rehydrated = YES;

	NSUInteger restoredTotal = 0;
	NSUInteger count = MIN(pages.count, lists.count);
	for (NSUInteger p = 0; p < count; p++) {
		id list = lists[p];
		if (!is_homescreen_list(list)) {
			id f = [list respondsToSelector:sel_registerName("folder")] ? ((id (*)(id, SEL))objc_msgSend)(list, sel_registerName("folder")) : nil;
			fp_log("hakios-freeplace: rehydrate skip p=%lu max=%lu folder=%s\n",
			    (unsigned long)p, (unsigned long)list_max_icons(list), f ? class_getName(object_getClass(f)) : "nil");
			continue;
		}
		/* Avoid double-hydration if spacers already present */
		if (list_spacer_count(list) > 0) {
			continue;
		}
		NSArray *indices = pages[p];
		if (![indices isKindOfClass:[NSArray class]] || indices.count == 0) {
			continue;
		}
		NSUInteger maxSlots = list_max_icons(list);
		for (id num in indices) {
			if (![num isKindOfClass:[NSNumber class]]) {
				continue;
			}
			NSInteger idx = [num integerValue];
			if (idx < 0 || (NSUInteger)idx > list_icons(list).count) {
				continue;
			}
			if (list_used_slots(list) >= maxSlots) {
				break;
			}
			raw_insert_spacer_at(list, (NSUInteger)idx);
			restoredTotal++;
		}
		trim_trailing_spacers(list);
	}
	if (restoredTotal > 0) {
		fp_log("hakios-freeplace: restored %lu spacers across %lu page(s)\n",
		    (unsigned long)restoredTotal, (unsigned long)count);
	}
}

/* ---------------- HakiosSpacerIcon methods ---------------- */

static BOOL spacer_ret_no(id self, SEL _cmd) { (void)self; (void)_cmd; return NO; }
static NSUInteger spacer_ret_zero(id self, SEL _cmd) { (void)self; (void)_cmd; return 0; }
static id spacer_ret_nil(id self, SEL _cmd) { (void)self; (void)_cmd; return nil; }
static id spacer_ret_empty_str(id self, SEL _cmd, id loc) { (void)self; (void)_cmd; (void)loc; return @""; }
static id spacer_ret_img(id self, SEL _cmd, SBIconImageInfo info) { (void)self; (void)_cmd; (void)info; return transparent_icon_image(); }

static void
register_spacer_class(void)
{
	Class leafCls = objc_getClass("SBLeafIcon");
	if (leafCls == Nil) {
		return;
	}
	g_spacer_cls = objc_getClass("HakiosSpacerIcon");
	if (g_spacer_cls != Nil) {
		return;
	}
	g_spacer_cls = objc_allocateClassPair(leafCls, "HakiosSpacerIcon", 0);
	if (g_spacer_cls == Nil) {
		return;
	}
	class_addMethod(g_spacer_cls, sel_registerName("isUninstallSupported"), (IMP)spacer_ret_no, "B@:");
	class_addMethod(g_spacer_cls, sel_registerName("allowsUninstall"), (IMP)spacer_ret_no, "B@:");
	class_addMethod(g_spacer_cls, sel_registerName("canBeReceivedByIcon"), (IMP)spacer_ret_no, "B@:");
	class_addMethod(g_spacer_cls, sel_registerName("canTighten"), (IMP)spacer_ret_no, "B@:");
	class_addMethod(g_spacer_cls, sel_registerName("isPlaceholder"), (IMP)spacer_ret_no, "B@:");
	class_addMethod(g_spacer_cls, sel_registerName("allowsLaunch"), (IMP)spacer_ret_no, "B@:");
	class_addMethod(g_spacer_cls, sel_registerName("gridSizeClass"), (IMP)spacer_ret_zero, "Q@:");
	class_addMethod(g_spacer_cls, sel_registerName("badgeValue"), (IMP)spacer_ret_nil, "@@:");
	class_addMethod(g_spacer_cls, sel_registerName("badgeNumberOrString"), (IMP)spacer_ret_nil, "@@:");
	class_addMethod(g_spacer_cls, sel_registerName("displayNameForLocation:"), (IMP)spacer_ret_empty_str, "@@:@");
	class_addMethod(g_spacer_cls, sel_registerName("generateIconImageWithInfo:"), (IMP)spacer_ret_img, "@@:{SBIconImageInfo={CGSize=dd}dd}");
	class_addMethod(g_spacer_cls, sel_registerName("iconImageWithInfo:"), (IMP)spacer_ret_img, "@@:{SBIconImageInfo={CGSize=dd}dd}");
	objc_registerClassPair(g_spacer_cls);
}

/* ---------------- SBIconView hooks ---------------- */

static BOOL (*orig_iv_allows_close)(id, SEL);
static BOOL (*orig_iv_should_close)(id, SEL);
static BOOL (*orig_iv_is_jittering)(id, SEL);
static void (*orig_iv_set_allows_jitter)(id, SEL, BOOL);
static double (*orig_iv_eff_alpha)(id, SEL);
static void (*orig_iv_layout)(id, SEL);
static id (*orig_iv_hit_test)(id, SEL, CGPoint, id);

static id
icon_of_view(id iv)
{
	SEL sel = sel_registerName("icon");
	if (iv != nil && [iv respondsToSelector:sel]) {
		return ((id (*)(id, SEL))objc_msgSend)(iv, sel);
	}
	return nil;
}

static BOOL
hook_iv_allows_close(id self, SEL _cmd)
{
	if (is_spacer_icon(icon_of_view(self))) {
		return NO;
	}
	return orig_iv_allows_close ? orig_iv_allows_close(self, _cmd) : NO;
}

static BOOL
hook_iv_should_close(id self, SEL _cmd)
{
	if (is_spacer_icon(icon_of_view(self))) {
		return NO;
	}
	return orig_iv_should_close ? orig_iv_should_close(self, _cmd) : NO;
}

static BOOL
hook_iv_is_jittering(id self, SEL _cmd)
{
	if (is_spacer_icon(icon_of_view(self))) {
		return NO;
	}
	return orig_iv_is_jittering ? orig_iv_is_jittering(self, _cmd) : NO;
}

static void
hook_iv_set_allows_jitter(id self, SEL _cmd, BOOL jitter)
{
	if (is_spacer_icon(icon_of_view(self))) {
		jitter = NO;
	}
	if (orig_iv_set_allows_jitter) {
		orig_iv_set_allows_jitter(self, _cmd, jitter);
	}
}

static double
hook_iv_eff_alpha(id self, SEL _cmd)
{
	if (is_spacer_icon(icon_of_view(self))) {
		return 0.0;
	}
	return orig_iv_eff_alpha ? orig_iv_eff_alpha(self, _cmd) : 1.0;
}

static char kHakiosWasSpacerViewKey;

static void
hook_iv_layout(id self, SEL _cmd)
{
	if (orig_iv_layout) {
		orig_iv_layout(self, _cmd);
	}
	UIView *v = (UIView *)self;
	if (is_spacer_icon(icon_of_view(self))) {
		v.alpha = 0.0;
		objc_setAssociatedObject(v, &kHakiosWasSpacerViewKey, @YES, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	} else if (objc_getAssociatedObject(v, &kHakiosWasSpacerViewKey) != nil) {
		objc_setAssociatedObject(v, &kHakiosWasSpacerViewKey, nil, OBJC_ASSOCIATION_ASSIGN);
		v.alpha = 1.0;
	}
}

static id
hook_iv_hit_test(id self, SEL _cmd, CGPoint pt, id event)
{
	if (is_spacer_icon(icon_of_view(self))) {
		return nil;
	}
	return orig_iv_hit_test ? orig_iv_hit_test(self, _cmd, pt, event) : nil;
}

/* ---------------- SBIconListModel hooks ---------------- */

static NSUInteger (*orig_list_free_slots)(id, SEL);
static BOOL (*orig_list_is_full)(id, SEL);
static BOOL (*orig_list_is_full_ph)(id, SEL);
static BOOL (*orig_list_can_add)(id, SEL, id);
static id (*orig_list_insert_grid)(id, SEL, id, NSUInteger, NSUInteger, NSUInteger);
static id (*orig_list_insert_coord)(id, SEL, id, SBIconCoordinate, NSUInteger, NSUInteger);

static void
make_room_by_consuming_spacers(id list, NSUInteger targetIdx, NSUInteger needSlots)
{
	if (needSlots == 0) {
		return;
	}
	NSUInteger removed = 0;

	/* 1. Consume spacer(s) directly at the drop index so surrounding icons stay put */
	while (removed < needSlots) {
		NSArray *icons = list_icons(list);
		if (targetIdx < icons.count && is_spacer_icon(icons[targetIdx])) {
			raw_remove_at(list, targetIdx);
			removed++;
		} else {
			break;
		}
	}

	/* 2. If page would still overflow maxNumberOfIcons (e.g. dropping a 2x2/4x2 widget),
	 *    consume remaining needed spacers from the end of the page. */
	NSUInteger maxSlots = list_max_icons(list);
	while (list_used_slots(list) + needSlots > maxSlots && removed < needSlots) {
		NSArray *icons = list_icons(list);
		NSInteger spIdx = -1;
		for (NSInteger i = (NSInteger)icons.count - 1; i >= 0; i--) {
			if (is_spacer_icon(icons[(NSUInteger)i])) {
				spIdx = i;
				break;
			}
		}
		if (spIdx < 0) {
			break;
		}
		raw_remove_at(list, (NSUInteger)spIdx);
		removed++;
	}
}

static NSUInteger
hook_list_free_slots(id self, SEL _cmd)
{
	NSUInteger orig = orig_list_free_slots ? orig_list_free_slots(self, _cmd) : 0;
	if (g_editing && !g_mutating && is_homescreen_list(self)) {
		return orig + list_spacer_count(self);
	}
	return orig;
}

static BOOL
hook_list_is_full(id self, SEL _cmd)
{
	BOOL orig = orig_list_is_full ? orig_list_is_full(self, _cmd) : NO;
	if (orig && g_editing && !g_mutating && is_homescreen_list(self) && list_spacer_count(self) > 0) {
		return NO;
	}
	return orig;
}

static BOOL
hook_list_is_full_ph(id self, SEL _cmd)
{
	BOOL orig = orig_list_is_full_ph ? orig_list_is_full_ph(self, _cmd) : NO;
	if (orig && g_editing && !g_mutating && is_homescreen_list(self) && list_spacer_count(self) > 0) {
		return NO;
	}
	return orig;
}

static BOOL
hook_list_can_add(id self, SEL _cmd, id icon)
{
	BOOL orig = orig_list_can_add ? orig_list_can_add(self, _cmd, icon) : NO;
	if (!orig && g_editing && !g_mutating && icon != nil && !is_spacer_icon(icon) && is_homescreen_list(self)) {
		NSUInteger need = slots_for_icon(self, icon);
		if (list_spacer_count(self) >= need) {
			return YES;
		}
	}
	return orig;
}

static id
hook_list_insert_idx(id self, SEL _cmd, id icon, NSUInteger idx, NSUInteger opts)
{
	if (!g_mutating && icon != nil && !is_spacer_icon(icon) && is_homescreen_list(self) && list_spacer_count(self) > 0) {
		NSUInteger need = slots_for_icon(self, icon);
		make_room_by_consuming_spacers(self, idx, need);
		NSUInteger cnt = list_icons(self).count;
		if (idx > cnt) {
			idx = cnt;
		}
	}
	id res = nil;
	g_mutating++;
	@try {
		if (orig_list_insert_idx) {
			res = orig_list_insert_idx(self, _cmd, icon, idx, opts);
		}
	} @finally {
		g_mutating--;
	}
	return res;
}

static id
hook_list_insert_grid(id self, SEL _cmd, id icon, NSUInteger cellIdx, NSUInteger gOpts, NSUInteger mOpts)
{
	if (!g_mutating && icon != nil && !is_spacer_icon(icon) && is_homescreen_list(self) && list_spacer_count(self) > 0) {
		NSUInteger need = slots_for_icon(self, icon);
		NSUInteger targetIdx = NSNotFound;
		SEL atCellSel = sel_registerName("iconAtGridCellIndex:gridCellInfoOptions:");
		SEL idxForSel = sel_registerName("indexForIcon:");
		if ([self respondsToSelector:atCellSel] && [self respondsToSelector:idxForSel]) {
			id existing = ((id (*)(id, SEL, NSUInteger, NSUInteger))objc_msgSend)(self, atCellSel, cellIdx, gOpts);
			if (is_spacer_icon(existing)) {
				targetIdx = ((NSUInteger (*)(id, SEL, id))objc_msgSend)(self, idxForSel, existing);
			}
		}
		make_room_by_consuming_spacers(self, targetIdx, need);
	}
	id res = nil;
	g_mutating++;
	@try {
		if (orig_list_insert_grid) {
			res = orig_list_insert_grid(self, _cmd, icon, cellIdx, gOpts, mOpts);
		}
	} @finally {
		g_mutating--;
	}
	return res;
}

static id
hook_list_insert_coord(id self, SEL _cmd, id icon, SBIconCoordinate coord, NSUInteger gOpts, NSUInteger mOpts)
{
	if (!g_mutating && icon != nil && !is_spacer_icon(icon) && is_homescreen_list(self) && list_spacer_count(self) > 0) {
		NSUInteger need = slots_for_icon(self, icon);
		NSUInteger targetIdx = NSNotFound;
		SEL atCoordSel = sel_registerName("iconAtCoordinate:gridCellInfoOptions:");
		SEL idxForSel = sel_registerName("indexForIcon:");
		if ([self respondsToSelector:atCoordSel] && [self respondsToSelector:idxForSel]) {
			id existing = ((id (*)(id, SEL, SBIconCoordinate, NSUInteger))objc_msgSend)(self, atCoordSel, coord, gOpts);
			if (is_spacer_icon(existing)) {
				targetIdx = ((NSUInteger (*)(id, SEL, id))objc_msgSend)(self, idxForSel, existing);
			}
		}
		make_room_by_consuming_spacers(self, targetIdx, need);
	}
	id res = nil;
	g_mutating++;
	@try {
		if (orig_list_insert_coord) {
			res = orig_list_insert_coord(self, _cmd, icon, coord, gOpts, mOpts);
		}
	} @finally {
		g_mutating--;
	}
	return res;
}

static BOOL
hook_list_add_opts(id self, SEL _cmd, id icon, NSUInteger opts)
{
	if (g_editing && !g_mutating && icon != nil && !is_spacer_icon(icon) && is_homescreen_list(self) && list_spacer_count(self) > 0) {
		NSUInteger need = slots_for_icon(self, icon);
		/* Replace the first open spacer on the page when adding from Widget Gallery in edit mode */
		NSArray *icons = list_icons(self);
		NSUInteger firstSp = NSNotFound;
		for (NSUInteger i = 0; i < icons.count; i++) {
			if (is_spacer_icon(icons[i])) {
				firstSp = i;
				break;
			}
		}
		make_room_by_consuming_spacers(self, firstSp, need);
		if (firstSp != NSNotFound && orig_list_insert_idx) {
			NSUInteger cnt = list_icons(self).count;
			if (firstSp > cnt) {
				firstSp = cnt;
			}
			g_mutating++;
			@try {
				orig_list_insert_idx(self, sel_registerName("insertIcon:atIndex:options:"), icon, firstSp, opts);
			} @finally {
				g_mutating--;
			}
			return [list_icons(self) containsObject:icon];
		}
	}
	BOOL ok = NO;
	g_mutating++;
	@try {
		if (orig_list_add_opts) {
			ok = orig_list_add_opts(self, _cmd, icon, opts);
		}
	} @finally {
		g_mutating--;
	}
	return ok;
}

static void
hook_list_remove_icon_opts(id self, SEL _cmd, id icon, NSUInteger opts)
{
	if (!g_editing || g_mutating || icon == nil || is_spacer_icon(icon) || is_placeholder_icon(icon) || !is_homescreen_list(self)) {
		if (orig_list_remove_icon_opts) {
			orig_list_remove_icon_opts(self, _cmd, icon, opts);
		}
		return;
	}
	NSArray *before = list_icons(self);
	NSUInteger idx = [before indexOfObjectIdenticalTo:icon];
	NSUInteger usedBefore = list_used_slots(self);

	g_mutating++;
	@try {
		if (orig_list_remove_icon_opts) {
			orig_list_remove_icon_opts(self, _cmd, icon, opts);
		}
	} @finally {
		g_mutating--;
	}

	NSUInteger usedAfter = list_used_slots(self);
	if (idx != NSNotFound && usedBefore > usedAfter && idx < list_icons(self).count) {
		NSUInteger freed = usedBefore - usedAfter;
		if (freed > 16) {
			freed = 16;
		}
		for (NSUInteger i = 0; i < freed; i++) {
			if (list_used_slots(self) >= list_max_icons(self)) {
				break;
			}
			raw_insert_spacer_at(self, idx + i);
		}
	}
}

static void
hook_list_remove_idx_opts(id self, SEL _cmd, NSUInteger idx, NSUInteger opts)
{
	NSArray *before = list_icons(self);
	id icon = (idx < before.count) ? before[idx] : nil;
	if (!g_editing || g_mutating || icon == nil || is_spacer_icon(icon) || is_placeholder_icon(icon) || !is_homescreen_list(self)) {
		if (orig_list_remove_idx_opts) {
			orig_list_remove_idx_opts(self, _cmd, idx, opts);
		}
		return;
	}
	NSUInteger usedBefore = list_used_slots(self);

	g_mutating++;
	@try {
		if (orig_list_remove_idx_opts) {
			orig_list_remove_idx_opts(self, _cmd, idx, opts);
		}
	} @finally {
		g_mutating--;
	}

	NSUInteger usedAfter = list_used_slots(self);
	if (usedBefore > usedAfter && idx < list_icons(self).count) {
		NSUInteger freed = usedBefore - usedAfter;
		if (freed > 16) {
			freed = 16;
		}
		for (NSUInteger i = 0; i < freed; i++) {
			if (list_used_slots(self) >= list_max_icons(self)) {
				break;
			}
			raw_insert_spacer_at(self, idx + i);
		}
	}
}

/* ---------------- SBHIconManager editing hooks ---------------- */

static void (*orig_mgr_set_editing_fb)(id, SEL, BOOL, id);
static void (*orig_mgr_set_editing)(id, SEL, BOOL);

static void
handle_editing_transition(id mgr, BOOL nowEditing)
{
	if (nowEditing == g_editing) {
		return;
	}
	g_editing = nowEditing;

	id rootFolder = nil;
	SEL rfSel = sel_registerName("rootFolder");
	if ([mgr respondsToSelector:rfSel]) {
		rootFolder = ((id (*)(id, SEL))objc_msgSend)(mgr, rfSel);
	}
	if (rootFolder == nil) {
		return;
	}
	if (!g_rehydrated) {
		rehydrate_freeplace_state(rootFolder);
	}

	if (nowEditing) {
		SEL listsSel = sel_registerName("lists");
		if ([rootFolder respondsToSelector:listsSel]) {
			NSArray *lists = [((NSArray *(*)(id, SEL))objc_msgSend)(rootFolder, listsSel) copy];
			for (id list in lists) {
				pad_list_for_editing(list);
			}
		}
	} else {
		cleanup_folder_after_editing(rootFolder);
		save_freeplace_state(rootFolder);
	}
}

static void
hook_mgr_set_editing_fb(id self, SEL _cmd, BOOL editing, id fb)
{
	if (orig_mgr_set_editing_fb) {
		orig_mgr_set_editing_fb(self, _cmd, editing, fb);
	}
	handle_editing_transition(self, editing);
}

static void
hook_mgr_set_editing(id self, SEL _cmd, BOOL editing)
{
	if (orig_mgr_set_editing) {
		orig_mgr_set_editing(self, _cmd, editing);
	}
	handle_editing_transition(self, editing);
}

/* ---------------- SBIconStateArchiver + SBIconModel persistence hooks ---------------- */

static id (*orig_archive_root)(id, SEL, id, id);
static void (*orig_model_layout)(id, SEL);

static id
strip_spacers_from_archive_obj(id obj)
{
	if ([obj isKindOfClass:[NSArray class]]) {
		NSArray *arr = (NSArray *)obj;
		NSMutableArray *out = [NSMutableArray arrayWithCapacity:arr.count];
		for (id item in arr) {
			if ([item isKindOfClass:[NSString class]] && [(NSString *)item hasPrefix:kHakiosSpacerPrefix]) {
				continue;
			}
			[out addObject:strip_spacers_from_archive_obj(item)];
		}
		return out;
	}
	if ([obj isKindOfClass:[NSDictionary class]]) {
		NSDictionary *dict = (NSDictionary *)obj;
		NSMutableDictionary *out = [NSMutableDictionary dictionaryWithCapacity:dict.count];
		for (id key in dict) {
			out[key] = strip_spacers_from_archive_obj(dict[key]);
		}
		return out;
	}
	return obj;
}

static id
hook_archive_root(id self, SEL _cmd, id model, id metadata)
{
	id rootFolder = nil;
	SEL rfSel = sel_registerName("rootFolder");
	if (model != nil && [model respondsToSelector:rfSel]) {
		rootFolder = ((id (*)(id, SEL))objc_msgSend)(model, rfSel);
	}
	if (rootFolder != nil) {
		save_freeplace_state(rootFolder);
	}
	id archived = orig_archive_root ? orig_archive_root(self, _cmd, model, metadata) : nil;
	if (archived == nil) {
		return nil;
	}
	return strip_spacers_from_archive_obj(archived);
}

static void
hook_model_layout(id self, SEL _cmd)
{
	if (orig_model_layout) {
		orig_model_layout(self, _cmd);
	}
	SEL rfSel = sel_registerName("rootFolder");
	if ([self respondsToSelector:rfSel]) {
		id rootFolder = ((id (*)(id, SEL))objc_msgSend)(self, rfSel);
		rehydrate_freeplace_state(rootFolder);
	}
}

/* ---------------- swizzle helper & constructor ---------------- */

static BOOL
swizzle_instance(Class cls, const char *selName, IMP replacement, IMP *outOrig, char expectedRet)
{
	if (cls == Nil) {
		return NO;
	}
	SEL sel = sel_registerName(selName);
	Method m = class_getInstanceMethod(cls, sel);
	if (m == NULL) {
		return NO;
	}
	const char *enc = method_getTypeEncoding(m);
	if (expectedRet != 0 && enc != NULL && enc[0] != expectedRet) {
		/* Accept 'c' for BOOL on older encodings when 'B' expected */
		if (!(expectedRet == 'B' && enc[0] == 'c')) {
			fp_log("hakios-freeplace: skip %s -[%s] encoding mismatch (%s != %c)\n",
			    class_getName(cls), selName, enc, expectedRet);
			return NO;
		}
	}
	/* Prefer class_addMethod so inherited methods (e.g. UIView -layoutSubviews / -hitTest:withEvent:)
	 * are overridden only on cls and never mutated on the superclass. */
	IMP prev = method_getImplementation(m);
	if (class_addMethod(cls, sel, replacement, enc)) {
		*outOrig = prev;
	} else {
		*outOrig = method_setImplementation(m, replacement);
	}
	return YES;
}

static BOOL
swizzle_class(Class cls, const char *selName, IMP replacement, IMP *outOrig, char expectedRet)
{
	if (cls == Nil) {
		return NO;
	}
	SEL sel = sel_registerName(selName);
	Method m = class_getClassMethod(cls, sel);
	if (m == NULL) {
		return NO;
	}
	const char *enc = method_getTypeEncoding(m);
	if (expectedRet != 0 && enc != NULL && enc[0] != expectedRet) {
		fp_log("hakios-freeplace: skip +%s [%s] encoding mismatch (%s != %c)\n",
		    class_getName(cls), selName, enc, expectedRet);
		return NO;
	}
	/* Prefer class_addMethod so inherited methods (e.g. UIView -layoutSubviews / -hitTest:withEvent:)
	 * are overridden only on cls and never mutated on the superclass. */
	IMP prev = method_getImplementation(m);
	if (class_addMethod(cls, sel, replacement, enc)) {
		*outOrig = prev;
	} else {
		*outOrig = method_setImplementation(m, replacement);
	}
	return YES;
}

static void
install_freeplace_hooks(void)
{
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		register_spacer_class();
		if (g_spacer_cls == Nil) {
			NSLog(@"hakios-freeplace: SBLeafIcon not loaded; skipping");
			return;
		}

		int hooks = 0;

		Class ivCls = objc_getClass("SBIconView");
		hooks += swizzle_instance(ivCls, "allowsCloseBox", (IMP)hook_iv_allows_close, (IMP *)&orig_iv_allows_close, 'B');
		hooks += swizzle_instance(ivCls, "shouldShowCloseBox", (IMP)hook_iv_should_close, (IMP *)&orig_iv_should_close, 'B');
		hooks += swizzle_instance(ivCls, "isJittering", (IMP)hook_iv_is_jittering, (IMP *)&orig_iv_is_jittering, 'B');
		hooks += swizzle_instance(ivCls, "setAllowsJitter:", (IMP)hook_iv_set_allows_jitter, (IMP *)&orig_iv_set_allows_jitter, 'v');
		hooks += swizzle_instance(ivCls, "effectiveIconImageAlpha", (IMP)hook_iv_eff_alpha, (IMP *)&orig_iv_eff_alpha, 'd');
		hooks += swizzle_instance(ivCls, "layoutSubviews", (IMP)hook_iv_layout, (IMP *)&orig_iv_layout, 'v');
		hooks += swizzle_instance(ivCls, "hitTest:withEvent:", (IMP)hook_iv_hit_test, (IMP *)&orig_iv_hit_test, '@');

		Class listCls = objc_getClass("SBIconListModel");
		hooks += swizzle_instance(listCls, "numberOfFreeSlots", (IMP)hook_list_free_slots, (IMP *)&orig_list_free_slots, 'Q');
		hooks += swizzle_instance(listCls, "isFull", (IMP)hook_list_is_full, (IMP *)&orig_list_is_full, 'B');
		hooks += swizzle_instance(listCls, "isFullIncludingPlaceholders", (IMP)hook_list_is_full_ph, (IMP *)&orig_list_is_full_ph, 'B');
		hooks += swizzle_instance(listCls, "canAddIcon:", (IMP)hook_list_can_add, (IMP *)&orig_list_can_add, 'B');
		hooks += swizzle_instance(listCls, "insertIcon:atIndex:options:", (IMP)hook_list_insert_idx, (IMP *)&orig_list_insert_idx, '@');
		hooks += swizzle_instance(listCls, "insertIcon:atGridCellIndex:gridCellInfoOptions:mutationOptions:", (IMP)hook_list_insert_grid, (IMP *)&orig_list_insert_grid, '@');
		hooks += swizzle_instance(listCls, "insertIcon:atCoordinate:gridCellInfoOptions:mutationOptions:", (IMP)hook_list_insert_coord, (IMP *)&orig_list_insert_coord, '@');
		hooks += swizzle_instance(listCls, "addIcon:options:", (IMP)hook_list_add_opts, (IMP *)&orig_list_add_opts, 'B');
		hooks += swizzle_instance(listCls, "removeIcon:options:", (IMP)hook_list_remove_icon_opts, (IMP *)&orig_list_remove_icon_opts, 'v');
		hooks += swizzle_instance(listCls, "removeIconAtIndex:options:", (IMP)hook_list_remove_idx_opts, (IMP *)&orig_list_remove_idx_opts, 'v');

		Class mgrCls = objc_getClass("SBHIconManager");
		if (!swizzle_instance(mgrCls, "setEditing:withFeedbackBehavior:", (IMP)hook_mgr_set_editing_fb, (IMP *)&orig_mgr_set_editing_fb, 'v')) {
			hooks += swizzle_instance(mgrCls, "setEditing:", (IMP)hook_mgr_set_editing, (IMP *)&orig_mgr_set_editing, 'v');
		} else {
			hooks++;
		}

		Class archCls = objc_getClass("SBIconStateArchiver");
		hooks += swizzle_class(archCls, "archiveRootFolderInModel:metadata:", (IMP)hook_archive_root, (IMP *)&orig_archive_root, '@');

		Class modelCls = objc_getClass("SBHIconModel");
		if (modelCls == Nil) {
			modelCls = objc_getClass("SBIconModel");
		}
		hooks += swizzle_instance(modelCls, "layout", (IMP)hook_model_layout, (IMP *)&orig_model_layout, 'v');

		fp_log("hakios-freeplace: active (%d hooks installed)\n", hooks);

		/* libhakios-tweaks may load after initial SBHIconModel -layout; rehydrate active rootFolder once ready */
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
			if (g_rehydrated) {
				return;
			}
			Class icCls = objc_getClass("SBIconController");
			SEL sharedSel = sel_registerName("sharedInstance");
			if (icCls == Nil || ![icCls respondsToSelector:sharedSel]) {
				return;
			}
			id ic = ((id (*)(id, SEL))objc_msgSend)((id)icCls, sharedSel);
			if (ic == nil) {
				return;
			}
			id rf = nil;
			SEL mgrSel = sel_registerName("iconManager");
			SEL rfSel = sel_registerName("rootFolder");
			if ([ic respondsToSelector:mgrSel]) {
				id mgr = ((id (*)(id, SEL))objc_msgSend)(ic, mgrSel);
				if (mgr != nil && [mgr respondsToSelector:rfSel]) {
					rf = ((id (*)(id, SEL))objc_msgSend)(mgr, rfSel);
				}
			}
			if (rf == nil && [ic respondsToSelector:rfSel]) {
				rf = ((id (*)(id, SEL))objc_msgSend)(ic, rfSel);
			}
			if (rf != nil) {
				rehydrate_freeplace_state(rf);
			}
		});
	});
}

__attribute__((constructor))
static void
hakios_freeplace_init(void)
{
	@autoreleasepool {
		NSString *bid = [[NSBundle mainBundle] bundleIdentifier];
		if (bid != nil && ![bid isEqualToString:@"com.apple.springboard"]) {
			return;
		}
		if (bootarg_has_flag("freeplace=0")) {
			g_enabled = NO;
			fp_log("hakios-freeplace: disabled by boot-arg freeplace=0\n");
			return;
		}
		NSDictionary *prefs = [NSDictionary dictionaryWithContentsOfFile:kHakiosFreePlacePrefs];
		if ([prefs isKindOfClass:[NSDictionary class]] && prefs[@"Enabled"] != nil && ![prefs[@"Enabled"] boolValue]) {
			g_enabled = NO;
			fp_log("hakios-freeplace: disabled by preference\n");
			return;
		}

		if (objc_getClass("SBLeafIcon") != Nil) {
			install_freeplace_hooks();
		} else {
			dispatch_async(dispatch_get_main_queue(), ^{
				install_freeplace_hooks();
			});
		}
	}
}
