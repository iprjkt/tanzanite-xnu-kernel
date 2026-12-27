/*
 * import-photo: import image files (e.g. copied via scp to /private/var/mobile/Documents/)
 * into the iOS Photos library (assetsd via PhotoKit) AND expose them in Files.app
 * ("On My iPhone" -> group.com.apple.FileProvider.LocalStorage/File Provider Storage).
 *
 * Usage:
 *   /hakios/bin/import-photo /path/to/img.jpg [more...]
 *   /hakios/bin/import-photo --scan-documents   (or no arguments: scans /private/var/mobile/Documents)
 */
#import <Foundation/Foundation.h>
#import <Photos/Photos.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static BOOL is_image_ext(NSString *ext) {
	NSString *low = ext.lowercaseString;
	return [low isEqualToString:@"jpg"] || [low isEqualToString:@"jpeg"] ||
	       [low isEqualToString:@"png"] || [low isEqualToString:@"heic"] ||
	       [low isEqualToString:@"heif"] || [low isEqualToString:@"webp"] ||
	       [low isEqualToString:@"gif"];
}

static NSString *find_local_storage_dir(void) {
	NSString *base = @"/private/var/mobile/Containers/Shared/AppGroup";
	NSFileManager *fm = [NSFileManager defaultManager];
	NSArray<NSString *> *entries = [fm contentsOfDirectoryAtPath:base error:nil];
	for (NSString *entry in entries) {
		NSString *meta = [[base stringByAppendingPathComponent:entry]
		    stringByAppendingPathComponent:@".com.apple.mobile_container_manager.metadata.plist"];
		NSDictionary *dict = [NSDictionary dictionaryWithContentsOfFile:meta];
		if ([dict[@"MCMMetadataIdentifier"] isEqualToString:@"group.com.apple.FileProvider.LocalStorage"]) {
			NSString *dir = [[base stringByAppendingPathComponent:entry]
			    stringByAppendingPathComponent:@"File Provider Storage"];
			if (![fm fileExistsAtPath:dir]) {
				[fm createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:nil];
			}
			return dir;
		}
	}
	return nil;
}

static BOOL import_one(NSString *path, NSString *filesDir) {
	NSFileManager *fm = [NSFileManager defaultManager];
	if (![fm fileExistsAtPath:path]) {
		fprintf(stderr, "import-photo: not found: %s\n", path.UTF8String);
		return NO;
	}
	if (filesDir != nil) {
		NSString *dst = [filesDir stringByAppendingPathComponent:path.lastPathComponent];
		if (![fm fileExistsAtPath:dst]) {
			NSError *cpErr = nil;
			if ([fm copyItemAtPath:path toPath:dst error:&cpErr]) {
				printf("Files.app: copied to %s\n", dst.UTF8String);
			} else {
				fprintf(stderr, "Files.app: copy failed for %s: %s\n",
				    path.UTF8String, cpErr.localizedDescription.UTF8String);
			}
		} else {
			printf("Files.app: already present at %s\n", dst.UTF8String);
		}
	}

	NSData *data = [NSData dataWithContentsOfFile:path];
	if (data == nil || data.length == 0) {
		fprintf(stderr, "Photos: failed to read %s\n", path.UTF8String);
		return NO;
	}
	PHAssetResourceCreationOptions *opts = [PHAssetResourceCreationOptions new];
	opts.originalFilename = path.lastPathComponent;
	__block NSString *localId = nil;
	NSError *err = nil;
	BOOL ok = [[PHPhotoLibrary sharedPhotoLibrary] performChangesAndWait:^{
		PHAssetCreationRequest *req = [PHAssetCreationRequest creationRequestForAsset];
		[req addResourceWithType:PHAssetResourceTypePhoto data:data options:opts];
		localId = req.placeholderForCreatedAsset.localIdentifier;
	} error:&err];
	if (ok) {
		printf("Photos: imported %s (id=%s)\n", path.UTF8String, localId ? localId.UTF8String : "?");
		return YES;
	}
	fprintf(stderr, "Photos: failed to import %s: %s\n",
	    path.UTF8String, err ? err.localizedDescription.UTF8String : "unknown error");
	return NO;
}

int main(int argc, char **argv) {
	@autoreleasepool {
		/* assetsd and FileProvider belong to mobile (uid/gid 501). */
		if (getuid() == 0) {
			if (setgid(501) != 0 || setuid(501) != 0) {
				perror("import-photo: setuid(501)");
			}
		}

		NSMutableArray<NSString *> *paths = [NSMutableArray array];
		if (argc <= 1 || (argc == 2 && strcmp(argv[1], "--scan-documents") == 0)) {
			NSString *docs = @"/private/var/mobile/Documents";
			NSArray<NSString *> *items = [[NSFileManager defaultManager] contentsOfDirectoryAtPath:docs error:nil];
			for (NSString *name in items) {
				if (is_image_ext(name.pathExtension)) {
					[paths addObject:[docs stringByAppendingPathComponent:name]];
				}
			}
			if (paths.count == 0) {
				printf("import-photo: no images found in %s\n", docs.UTF8String);
				return 0;
			}
		} else {
			for (int i = 1; i < argc; i++) {
				[paths addObject:[NSString stringWithUTF8String:argv[i]]];
			}
		}

		NSString *filesDir = find_local_storage_dir();
		int failures = 0;
		for (NSString *p in paths) {
			if (!import_one(p, filesDir)) {
				failures++;
			}
		}
		return failures ? 1 : 0;
	}
}
