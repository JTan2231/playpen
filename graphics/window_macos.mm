#include "window.hpp"
#import <AppKit/AppKit.h>
#include <cstring>

@interface PlaypenView : NSView <NSWindowDelegate> {
@public
    CGContextRef bitmap;
    bool closed;
}
@end

@implementation PlaypenView
- (void)windowWillClose:(NSNotification*)notification { closed = true; }
- (void)dealloc { CGContextRelease(bitmap); }

- (void)drawRect:(NSRect)rect {
    CGImageRef image = CGBitmapContextCreateImage(bitmap);
    CGContextRef context = NSGraphicsContext.currentContext.CGContext;
    CGContextSetInterpolationQuality(context, kCGInterpolationNone);
    CGContextDrawImage(context, self.bounds, image);
    CGImageRelease(image);
}
@end

namespace graphics {

struct Window::MacWindow {
    NSWindow* window;
    PlaypenView* view;
    int mouseX = 0, mouseY = 0;
    double scroll = 0;
};

Window::~Window() {
    @autoreleasepool {
        if (mac_ && !mac_->view->closed) [mac_->window close];
        delete mac_;
    }
}

bool Window::open(int width, int height, const char* title) {
    if (mac_ || width <= 0 || height <= 0 || !title) return false;
    // Leave terminal and headless fallback available outside a GUI session.
    CFDictionaryRef session = CGSessionCopyCurrentDictionary();
    if (!session) return false;
    CFRelease(session);

    @autoreleasepool {
        [NSApplication sharedApplication];
        [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
        [NSApp finishLaunching];

        NSRect frame = NSMakeRect(0, 0, width, height);
        PlaypenView* view = [[PlaypenView alloc] initWithFrame:frame];
        CGColorSpaceRef rgb = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        view->bitmap = CGBitmapContextCreate(nullptr, width, height, 8, width * sizeof(std::uint32_t),
            rgb, kCGBitmapByteOrder32Host | kCGImageAlphaNoneSkipFirst);
        CGColorSpaceRelease(rgb);
        if (!view->bitmap) return false;

        auto style = NSWindowStyleMaskTitled | NSWindowStyleMaskClosable | NSWindowStyleMaskMiniaturizable;
        NSWindow* window = [[NSWindow alloc] initWithContentRect:frame styleMask:style
                                             backing:NSBackingStoreBuffered defer:NO];
        if (!window) return false;
        window.releasedWhenClosed = NO;
        window.title = [NSString stringWithUTF8String:title];
        window.contentView = view;
        window.delegate = view;
        mac_ = new MacWindow{window, view};
        [window center];
        [window makeKeyAndOrderFront:nil];
        if (@available(macOS 14.0, *)) [NSApp activate];
        else [NSApp activateIgnoringOtherApps:YES];
        return true;
    }
}

bool Window::poll(ViewInput& input) {
    input = {};
    if (!mac_) return false;
    @autoreleasepool {
        while (NSEvent* event = [NSApp nextEventMatchingMask:NSEventMaskAny untilDate:NSDate.distantPast
                                      inMode:NSDefaultRunLoopMode dequeue:YES]) {
            if (event.type == NSEventTypeKeyUp) {
                keyUp(event.keyCode);
                [NSApp sendEvent:event];
            } else if (event.type == NSEventTypeKeyDown) {
                NSString* chars = event.charactersIgnoringModifiers;
                if (!chars.length) continue;
                unsigned key = [chars characterAtIndex:0];
                if (event.modifierFlags & NSEventModifierFlagCommand) {
                    if (key == 'q' || key == 'w') return false;
                    [NSApp sendEvent:event];
                    continue;
                }
                switch (key) {
                    case NSLeftArrowFunctionKey:  key = ViewInput::left; break;
                    case NSRightArrowFunctionKey: key = ViewInput::right; break;
                    case NSUpArrowFunctionKey:    key = ViewInput::up; break;
                    case NSDownArrowFunctionKey:  key = ViewInput::down; break;
                }
                if (!keyDown(input, event.keyCode, key, event.modifierFlags & NSEventModifierFlagShift,
                             event.modifierFlags & NSEventModifierFlagControl)) return false;
            } else if (event.type == NSEventTypeLeftMouseDown || event.type == NSEventTypeRightMouseDown
                       || event.type == NSEventTypeOtherMouseDown) {
                mac_->mouseX = int(event.locationInWindow.x);
                mac_->mouseY = int(event.locationInWindow.y);
                [NSApp sendEvent:event];
            } else if (event.type == NSEventTypeLeftMouseDragged || event.type == NSEventTypeRightMouseDragged
                       || event.type == NSEventTypeOtherMouseDragged) {
                // AppKit window coordinates increase upwards, framebuffer rows downwards.
                const int x = int(event.locationInWindow.x), y = int(event.locationInWindow.y);
                const bool orbit = event.type == NSEventTypeLeftMouseDragged;
                (orbit ? input.orbitX : input.panX) += x - mac_->mouseX;
                (orbit ? input.orbitY : input.panY) += mac_->mouseY - y;
                mac_->mouseX = x;
                mac_->mouseY = y;
            } else if (event.type == NSEventTypeScrollWheel) {
                // Accumulate trackpad motion in points into discrete wheel clicks.
                mac_->scroll += event.scrollingDeltaY / (event.hasPreciseScrollingDeltas ? 32 : 1);
                const int clicks = int(mac_->scroll);
                input.zoom += clicks;
                mac_->scroll -= clicks;
            } else {
                [NSApp sendEvent:event];
            }
        }
        [NSApp updateWindows];
        if (!mac_->window.isKeyWindow) held_.clear();
        repeatKeys(input);
        return !mac_->view->closed;
    }
}

bool Window::present(const std::uint32_t* pixels) {
    if (!mac_ || !pixels || mac_->view->closed) return false;
    @autoreleasepool {
        // Keep the last frame for AppKit redraws while the viewer is idle.
        CGContextRef bitmap = mac_->view->bitmap;
        std::memcpy(CGBitmapContextGetData(bitmap), pixels,
                    CGBitmapContextGetBytesPerRow(bitmap) * CGBitmapContextGetHeight(bitmap));
        [mac_->view display];
        return true;
    }
}

} // namespace graphics
