// macOS 原生 IOBluetooth RFCOMM SPP 字节流桥接器。
// 解决较新版本 macOS 上直接 open("/dev/cu.JDY-31-SPP") 无法自动建立 RFCOMM 链路的问题。
// 用法: bt_rfcomm_bridge <设备名或MAC地址> [rfcomm_channel_id]
// 协议: stdin -> RFCOMM TX，RFCOMM RX -> stdout，状态日志输出到 stderr。

#import <Foundation/Foundation.h>
#import <IOBluetooth/IOBluetooth.h>
#include <errno.h>
#include <signal.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;

static void handle_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static NSString *normalize_addr(NSString *s) {
    NSString *low = [[s lowercaseString] stringByReplacingOccurrencesOfString:@":" withString:@"-"];
    return low;
}

static void write_all_stdout(const uint8_t *buf, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(STDOUT_FILENO, buf + off, len - off);
        if (n > 0) {
            off += (size_t)n;
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            g_stop = 1;
            break;
        }
    }
}

@interface BridgeDelegate : NSObject <IOBluetoothRFCOMMChannelDelegate>
@property (nonatomic, assign) BOOL closed;
@end

@implementation BridgeDelegate
- (void)rfcommChannelOpenComplete:(IOBluetoothRFCOMMChannel *)rfcommChannel status:(IOReturn)error {
    (void)rfcommChannel;
    if (error != kIOReturnSuccess) {
        fprintf(stderr, "ERR openComplete status=0x%x\n", error);
        fflush(stderr);
        self.closed = YES;
        g_stop = 1;
    }
}

- (void)rfcommChannelData:(IOBluetoothRFCOMMChannel *)rfcommChannel
                     data:(void *)dataPointer
                   length:(size_t)dataLength {
    (void)rfcommChannel;
    if (dataPointer && dataLength > 0) {
        write_all_stdout((const uint8_t *)dataPointer, dataLength);
    }
}

- (void)rfcommChannelClosed:(IOBluetoothRFCOMMChannel *)rfcommChannel {
    (void)rfcommChannel;
    fprintf(stderr, "CLOSED\n");
    fflush(stderr);
    self.closed = YES;
    g_stop = 1;
}
@end

static IOBluetoothDevice *find_target_device(NSString *query) {
    NSString *normQuery = normalize_addr(query);
    NSArray *paired = [IOBluetoothDevice pairedDevices];
    for (IOBluetoothDevice *d in paired) {
        NSString *addr = d.addressString ? normalize_addr(d.addressString) : @"";
        NSString *name = d.name ? d.name : @"";
        if ([addr isEqualToString:normQuery] ||
            [[name lowercaseString] isEqualToString:[query lowercaseString]]) {
            return d;
        }
    }
    for (IOBluetoothDevice *d in paired) {
        NSString *name = d.name ? d.name : @"";
        if ([[name lowercaseString] containsString:[query lowercaseString]]) {
            return d;
        }
    }
    if (normQuery.length == 17) {
        return [IOBluetoothDevice deviceWithAddressString:normQuery];
    }
    return nil;
}

static BluetoothRFCOMMChannelID find_spp_channel(IOBluetoothDevice *dev) {
    NSArray *svcs = dev.services;
    for (IOBluetoothSDPServiceRecord *svc in svcs) {
        BluetoothRFCOMMChannelID chID = 0;
        if ([svc getRFCOMMChannelID:&chID] == kIOReturnSuccess && chID > 0) {
            return chID;
        }
    }
    return 1;
}

int main(int argc, const char *argv[]) {
    if (argc < 2) {
        fprintf(stderr, "ERR usage: %s <name_or_mac> [channel_id]\n", argv[0]);
        return 2;
    }

    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);
    signal(SIGPIPE, SIG_IGN);

    @autoreleasepool {
        NSString *target = [NSString stringWithUTF8String:argv[1]];
        BluetoothRFCOMMChannelID requestedCh = (argc >= 3) ? (BluetoothRFCOMMChannelID)atoi(argv[2]) : 0;

        IOBluetoothDevice *dev = find_target_device(target);
        if (!dev) {
            fprintf(stderr, "ERR device not found in pairedDevices: %s\n", argv[1]);
            fflush(stderr);
            return 3;
        }

        BluetoothRFCOMMChannelID chID = requestedCh > 0 ? requestedCh : find_spp_channel(dev);
        BridgeDelegate *del = [[BridgeDelegate alloc] init];
        IOBluetoothRFCOMMChannel *ch = nil;

        IOReturn rc = [dev openRFCOMMChannelSync:&ch withChannelID:chID delegate:del];
        if (rc != kIOReturnSuccess || !ch || !ch.isOpen) {
            fprintf(stderr, "ERR openRFCOMMChannelSync rc=0x%x ch=%u\n", rc, chID);
            fflush(stderr);
            return 4;
        }

        fprintf(stderr, "READY name=%s addr=%s ch=%u mtu=%u\n",
                dev.name ? dev.name.UTF8String : "unknown",
                dev.addressString ? dev.addressString.UTF8String : "unknown",
                chID,
                ch.getMTU);
        fflush(stderr);

        // 后台线程读取 stdin，投递到主线程（RunLoop 所属线程）执行 RFCOMM 发送。
        dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0), ^{
            uint8_t buf[256];
            while (!g_stop && !del.closed) {
                ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
                if (n > 0) {
                    NSData *chunk = [NSData dataWithBytes:buf length:(NSUInteger)n];
                    dispatch_sync(dispatch_get_main_queue(), ^{
                        if (g_stop || del.closed || !ch.isOpen) return;
                        uint16_t mtu = ch.getMTU;
                        if (mtu == 0) mtu = 128;
                        const uint8_t *ptr = (const uint8_t *)chunk.bytes;
                        NSUInteger remain = chunk.length;
                        while (remain > 0 && ch.isOpen && !g_stop) {
                            UInt16 step = (remain > mtu) ? mtu : (UInt16)remain;
                            IOReturn wrc = [ch writeSync:(void *)ptr length:step];
                            if (wrc != kIOReturnSuccess) {
                                fprintf(stderr, "ERR writeSync rc=0x%x\n", wrc);
                                fflush(stderr);
                                g_stop = 1;
                                break;
                            }
                            ptr += step;
                            remain -= step;
                        }
                    });
                } else if (n == 0) {
                    g_stop = 1;
                    break;
                } else if (errno != EINTR) {
                    g_stop = 1;
                    break;
                }
            }
        });

        while (!g_stop && !del.closed && ch.isOpen) {
            @autoreleasepool {
                [[NSRunLoop currentRunLoop]
                    runMode:NSDefaultRunLoopMode
                 beforeDate:[NSDate dateWithTimeIntervalSinceNow:0.02]];
            }
        }

        if (ch.isOpen) {
            [ch closeChannel];
        }
        if (dev.isConnected) {
            [dev closeConnection];
        }
    }
    return 0;
}
