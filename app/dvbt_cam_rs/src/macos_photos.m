#import <Foundation/Foundation.h>
#import <Photos/Photos.h>
#import <AVFoundation/AVFoundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static void copy_cstr(char *dst, int cap, NSString *src) {
    if (!dst || cap <= 0) return;
    const char *u = src ? src.UTF8String : "";
    if (!u) u = "";
    strncpy(dst, u, (size_t)(cap - 1));
    dst[cap - 1] = '\0';
}

static PHAuthorizationStatus ensure_photos_auth(void) {
    PHAuthorizationStatus st = [PHPhotoLibrary authorizationStatusForAccessLevel:PHAccessLevelReadWrite];
    if (st == PHAuthorizationStatusNotDetermined) {
        dispatch_semaphore_t sem = dispatch_semaphore_create(0);
        __block PHAuthorizationStatus res = PHAuthorizationStatusDenied;
        [PHPhotoLibrary requestAuthorizationForAccessLevel:PHAccessLevelReadWrite handler:^(PHAuthorizationStatus status) {
            res = status;
            dispatch_semaphore_signal(sem);
        }];
        dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, (int64_t)(60 * NSEC_PER_SEC)));
        st = res;
    }
    return st;
}

static BOOL auth_is_granted(PHAuthorizationStatus st) {
    return st == PHAuthorizationStatusAuthorized || st == PHAuthorizationStatusLimited;
}

static void append_collection(
    PHAssetCollection *col,
    NSString *kind,
    NSMutableSet<NSString *> *seen,
    NSMutableArray<NSDictionary *> *albums
) {
    if (!col || !col.localIdentifier || [seen containsObject:col.localIdentifier]) return;
    PHFetchOptions *imgOpts = [[PHFetchOptions alloc] init];
    imgOpts.predicate = [NSPredicate predicateWithFormat:@"mediaType == %d", (int)PHAssetMediaTypeImage];
    NSUInteger nImg = [PHAsset fetchAssetsInAssetCollection:col options:imgOpts].count;

    PHFetchOptions *vidOpts = [[PHFetchOptions alloc] init];
    vidOpts.predicate = [NSPredicate predicateWithFormat:@"mediaType == %d", (int)PHAssetMediaTypeVideo];
    NSUInteger nVid = [PHAsset fetchAssetsInAssetCollection:col options:vidOpts].count;

    NSUInteger total = nImg + nVid;
    if (total == 0) return;

    [seen addObject:col.localIdentifier];
    NSString *title = (col.localizedTitle && col.localizedTitle.length > 0) ? col.localizedTitle : @"Untitled Album";
    [albums addObject:@{
        @"id": col.localIdentifier,
        @"title": title,
        @"count": @(total),
        @"images": @(nImg),
        @"videos": @(nVid),
        @"kind": kind
    }];
}

// Lists Apple Photos / iCloud Photo Library albums as JSON into out_json.
// Returns 1 on success, 0 on error/denied (out_json still contains valid JSON).
int dvbt_macos_list_photo_albums(char *out_json, int out_cap) {
    @autoreleasepool {
        if (!out_json || out_cap < 32) return 0;
        PHAuthorizationStatus st = ensure_photos_auth();
        if (!auth_is_granted(st)) {
            NSDictionary *err = @{
                @"ok": @NO,
                @"supported": @YES,
                @"denied": @YES,
                @"error": @"Photos access denied. Allow Tezuka DVB-T Webcam in System Settings -> Privacy & Security -> Photos."
            };
            NSData *d = [NSJSONSerialization dataWithJSONObject:err options:0 error:nil];
            copy_cstr(out_json, out_cap, d ? [[NSString alloc] initWithData:d encoding:NSUTF8StringEncoding] : @"{\"ok\":false}");
            return 0;
        }

        NSMutableSet<NSString *> *seen = [NSMutableSet set];
        NSMutableArray<NSDictionary *> *albums = [NSMutableArray array];

        // 1. User albums (includes all iCloud Photo Library synced albums)
        PHFetchResult<PHAssetCollection *> *userAlbums = [PHAssetCollection
            fetchAssetCollectionsWithType:PHAssetCollectionTypeAlbum
                                  subtype:PHAssetCollectionSubtypeAlbumRegular
                                  options:nil];
        for (PHAssetCollection *col in userAlbums) {
            append_collection(col, @"album", seen, albums);
        }

        // 2. iCloud Shared Albums
        PHFetchResult<PHAssetCollection *> *sharedAlbums = [PHAssetCollection
            fetchAssetCollectionsWithType:PHAssetCollectionTypeAlbum
                                  subtype:PHAssetCollectionSubtypeAlbumCloudShared
                                  options:nil];
        for (PHAssetCollection *col in sharedAlbums) {
            append_collection(col, @"shared", seen, albums);
        }

        // 3. Other synced/imported albums
        PHFetchResult<PHAssetCollection *> *otherAlbums = [PHAssetCollection
            fetchAssetCollectionsWithType:PHAssetCollectionTypeAlbum
                                  subtype:PHAssetCollectionSubtypeAny
                                  options:nil];
        for (PHAssetCollection *col in otherAlbums) {
            append_collection(col, @"album", seen, albums);
        }

        // 4. Key Smart Albums (Favorites, Recents / All Photos, Videos, Screenshots)
        PHAssetCollectionSubtype smarts[] = {
            PHAssetCollectionSubtypeSmartAlbumFavorites,
            PHAssetCollectionSubtypeSmartAlbumUserLibrary,
            PHAssetCollectionSubtypeSmartAlbumVideos,
            PHAssetCollectionSubtypeSmartAlbumScreenshots,
        };
        for (size_t i = 0; i < sizeof(smarts) / sizeof(smarts[0]); i++) {
            PHFetchResult<PHAssetCollection *> *res = [PHAssetCollection
                fetchAssetCollectionsWithType:PHAssetCollectionTypeSmartAlbum
                                      subtype:smarts[i]
                                      options:nil];
            for (PHAssetCollection *col in res) {
                append_collection(col, @"smart", seen, albums);
            }
        }

        NSDictionary *resp = @{
            @"ok": @YES,
            @"supported": @YES,
            @"albums": albums
        };
        NSData *data = [NSJSONSerialization dataWithJSONObject:resp options:0 error:nil];
        if (!data) {
            copy_cstr(out_json, out_cap, @"{\"ok\":false,\"error\":\"JSON serialization failed\"}");
            return 0;
        }
        NSString *js = [[NSString alloc] initWithData:data encoding:NSUTF8StringEncoding];
        copy_cstr(out_json, out_cap, js);
        return 1;
    }
}

static BOOL write_oriented_jpeg(NSData *imgData, NSString *destPath) {
    if (!imgData || imgData.length == 0) return NO;
    CGImageSourceRef src = CGImageSourceCreateWithData((__bridge CFDataRef)imgData, NULL);
    if (!src) return NO;
    NSDictionary *thumbOpts = @{
        (id)kCGImageSourceCreateThumbnailFromImageAlways: @YES,
        (id)kCGImageSourceCreateThumbnailWithTransform: @YES,
        (id)kCGImageSourceShouldCacheImmediately: @YES,
        (id)kCGImageSourceThumbnailMaxPixelSize: @1920,
    };
    CGImageRef cgImg = CGImageSourceCreateThumbnailAtIndex(src, 0, (__bridge CFDictionaryRef)thumbOpts);
    CFRelease(src);
    if (!cgImg) return NO;

    NSURL *outUrl = [NSURL fileURLWithPath:destPath];
    CGImageDestinationRef dst = CGImageDestinationCreateWithURL(
        (__bridge CFURLRef)outUrl,
        (__bridge CFStringRef)@"public.jpeg",
        1,
        NULL
    );
    if (!dst) {
        CGImageRelease(cgImg);
        return NO;
    }
    NSDictionary *dstProps = @{
        (id)kCGImageDestinationLossyCompressionQuality: @0.90,
    };
    CGImageDestinationAddImage(dst, cgImg, (__bridge CFDictionaryRef)dstProps);
    BOOL ok = CGImageDestinationFinalize(dst);
    CFRelease(dst);
    CGImageRelease(cgImg);
    return ok;
}

// Exports up to max_items images/videos from an Apple Photos / iCloud album into dest_dir.
// Returns exported item count (>= 0) on success, or -1 on error (with err_buf populated).
int dvbt_macos_export_photo_album(
    const char *album_id,
    const char *dest_dir,
    int max_items,
    char *err_buf,
    int err_cap
) {
    @autoreleasepool {
        if (err_buf && err_cap > 0) err_buf[0] = '\0';
        if (!album_id || !album_id[0] || !dest_dir || !dest_dir[0]) {
            copy_cstr(err_buf, err_cap, @"Invalid album ID or destination directory.");
            return -1;
        }
        PHAuthorizationStatus st = ensure_photos_auth();
        if (!auth_is_granted(st)) {
            copy_cstr(err_buf, err_cap, @"Photos access denied. Enable in System Settings -> Privacy & Security -> Photos.");
            return -1;
        }

        NSString *aid = [NSString stringWithUTF8String:album_id];
        NSString *dir = [NSString stringWithUTF8String:dest_dir];
        if (max_items <= 0) max_items = 120;
        if (max_items > 400) max_items = 400;

        PHFetchResult<PHAssetCollection *> *cols = [PHAssetCollection
            fetchAssetCollectionsWithLocalIdentifiers:@[aid]
                                              options:nil];
        PHAssetCollection *col = cols.firstObject;
        if (!col) {
            copy_cstr(err_buf, err_cap, @"Selected Photos album was not found.");
            return -1;
        }

        NSFileManager *fm = [NSFileManager defaultManager];
        [fm removeItemAtPath:dir error:nil];
        NSError *mkErr = nil;
        if (![fm createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:&mkErr]) {
            copy_cstr(err_buf, err_cap, mkErr.localizedDescription ?: @"Failed to create cache directory.");
            return -1;
        }

        PHFetchOptions *opts = [[PHFetchOptions alloc] init];
        opts.predicate = [NSPredicate predicateWithFormat:@"mediaType == %d OR mediaType == %d",
                          (int)PHAssetMediaTypeImage, (int)PHAssetMediaTypeVideo];
        opts.sortDescriptors = @[[NSSortDescriptor sortDescriptorWithKey:@"creationDate" ascending:YES]];
        PHFetchResult<PHAsset *> *assets = [PHAsset fetchAssetsInAssetCollection:col options:opts];
        if (assets.count == 0) {
            copy_cstr(err_buf, err_cap, @"Album contains no supported photos or videos.");
            return 0;
        }

        PHImageManager *mgr = [PHImageManager defaultManager];
        int exported = 0;
        NSUInteger limit = MIN(assets.count, (NSUInteger)max_items);

        for (NSUInteger idx = 0; idx < limit; idx++) {
            @autoreleasepool {
                PHAsset *asset = [assets objectAtIndex:idx];
                if (asset.mediaType == PHAssetMediaTypeImage) {
                    PHImageRequestOptions *ro = [[PHImageRequestOptions alloc] init];
                    ro.synchronous = YES;
                    ro.networkAccessAllowed = YES;
                    ro.deliveryMode = PHImageRequestOptionsDeliveryModeHighQualityFormat;
                    ro.version = PHImageRequestOptionsVersionCurrent;

                    __block NSData *imgData = nil;
                    [mgr requestImageDataAndOrientationForAsset:asset
                                                        options:ro
                                                  resultHandler:^(NSData * _Nullable imageData, NSString * _Nullable dataUTI, CGImagePropertyOrientation orientation, NSDictionary * _Nullable info) {
                        (void)dataUTI; (void)orientation; (void)info;
                        imgData = imageData;
                    }];
                    if (imgData && imgData.length > 0) {
                        NSString *fname = [NSString stringWithFormat:@"%04d_photo.jpg", exported + 1];
                        NSString *outPath = [dir stringByAppendingPathComponent:fname];
                        if (write_oriented_jpeg(imgData, outPath)) {
                            exported++;
                        }
                    }
                } else if (asset.mediaType == PHAssetMediaTypeVideo) {
                    PHVideoRequestOptions *vo = [[PHVideoRequestOptions alloc] init];
                    vo.networkAccessAllowed = YES;
                    vo.deliveryMode = PHVideoRequestOptionsDeliveryModeHighQualityFormat;
                    vo.version = PHVideoRequestOptionsVersionCurrent;

                    dispatch_semaphore_t sem = dispatch_semaphore_create(0);
                    __block NSURL *vidUrl = nil;
                    [mgr requestAVAssetForVideo:asset
                                        options:vo
                                  resultHandler:^(AVAsset * _Nullable avAsset, AVAudioMix * _Nullable audioMix, NSDictionary * _Nullable info) {
                        (void)audioMix; (void)info;
                        if ([avAsset isKindOfClass:[AVURLAsset class]]) {
                            vidUrl = ((AVURLAsset *)avAsset).URL;
                        }
                        dispatch_semaphore_signal(sem);
                    }];
                    dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, (int64_t)(30 * NSEC_PER_SEC)));
                    if (vidUrl && vidUrl.isFileURL && vidUrl.path.length > 0) {
                        NSString *ext = vidUrl.pathExtension.lowercaseString;
                        if (ext.length == 0) ext = @"mov";
                        NSString *fname = [NSString stringWithFormat:@"%04d_video.%@", exported + 1, ext];
                        NSString *outPath = [dir stringByAppendingPathComponent:fname];
                        if ([fm createSymbolicLinkAtPath:outPath withDestinationPath:vidUrl.path error:nil]
                            || [fm copyItemAtPath:vidUrl.path toPath:outPath error:nil]) {
                            exported++;
                        }
                    }
                }
            }
        }
        return exported;
    }
}
