/* SPDX-License-Identifier: GPL-2.0-only */
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include <ecrt.h>

/* Single-port and single-threaded shim for the selected kernel functions. */
#define EC_MAX_NUM_DEVICES 1
#define EC_FRAME_HEADER_SIZE 2
#define EC_DATAGRAM_HEADER_SIZE 10
#define EC_DATAGRAM_FOOTER_SIZE 2
#define EC_ADDR_LEN 4
#define ETH_DATA_LEN 1500
#define ETH_ZLEN 60
#define ETH_HLEN 14
#define FORCE_OUTPUT_CORRUPTED 0
#define DEBUG_REDUNDANCY 0
#define EC_IO_TIMEOUT 500
#define EC_SDO_INJECTION_TIMEOUT 10000
#define HZ 1000
#define max(a, b) ((a) > (b) ? (a) : (b))
#define unlikely(condition) (condition)
#define smp_load_acquire(pointer) (*(pointer))
#define smp_store_release(pointer, value) (*(pointer) = (value))

typedef enum { EC_DEVICE_MAIN, EC_DEVICE_BACKUP } ec_device_index_t;
enum {
    EC_DATAGRAM_APWR = 0x02,
    EC_DATAGRAM_FPWR = 0x05,
    EC_DATAGRAM_BWR = 0x08,
    EC_DATAGRAM_LWR = 0x0b,
    EC_DATAGRAM_LRW = 0x0c,
};
enum {
    EC_DATAGRAM_INIT, EC_DATAGRAM_QUEUED, EC_DATAGRAM_SENT,
    EC_DATAGRAM_RECEIVED, EC_DATAGRAM_TIMED_OUT, EC_DATAGRAM_ERROR,
};

struct list_head {
    struct list_head *next;
    struct list_head *prev;
};

static void INIT_LIST_HEAD(struct list_head *head)
{
    head->next = head;
    head->prev = head;
}

static int list_empty(const struct list_head *head)
{
    return head->next == head;
}

static void list_add_tail(struct list_head *node, struct list_head *head)
{
    node->prev = head->prev;
    node->next = head;
    head->prev->next = node;
    head->prev = node;
}

static void list_del_init(struct list_head *node)
{
    node->prev->next = node->next;
    node->next->prev = node->prev;
    INIT_LIST_HEAD(node);
}

#define object_for(node, type, member) \
    ((type *) ((char *) (node) - offsetof(type, member)))
#define list_for_each_entry(item, head, member) \
    for (struct list_head *entry = (head)->next; \
         entry != (head) && ((item) = object_for(entry, __typeof__(*(item)), member), 1); \
         entry = entry->next)
#define list_for_each_entry_safe(item, next_item, head, member) \
    for (struct list_head *entry = (head)->next, *next_node; \
         entry != (head) && ((item) = object_for(entry, __typeof__(*(item)), member), \
             (next_node = entry->next), \
             (next_item) = next_node == (head) ? NULL : \
                 object_for(next_node, __typeof__(*(next_item)), member), (void) (next_item), 1); \
         entry = next_node)

typedef unsigned long cycles_t;
static unsigned long jiffies;
#ifdef EC_HAVE_CYCLES
static cycles_t cycles_now, timeout_cycles, ext_injection_timeout_cycles;
static unsigned int cpu_khz = 1000000;

static cycles_t get_cycles(void)
{
    return cycles_now;
}
#else
static unsigned long timeout_jiffies, ext_injection_timeout_jiffies;
#endif

typedef struct {
    struct list_head queue;
    struct list_head sent;
    ec_device_index_t device_index;
    uint8_t type, index;
    uint8_t address[EC_ADDR_LEN];
    uint8_t *data;
    size_t data_size;
    uint16_t working_counter;
    int state;
    unsigned long jiffies_sent, jiffies_received;
    cycles_t cycles_sent, cycles_received;
    unsigned int skip_count;
} ec_datagram_t;

struct frame {
    _Alignas(uint16_t) uint8_t data[ETH_DATA_LEN];
    size_t size;
};

struct net_device {
    const char *name;
};

typedef struct {
    const struct net_device *dev;
    ec_master_t *master;
    int link_state, wire_up;
    unsigned long jiffies_poll;
    cycles_t cycles_poll;
    unsigned int sent_frames, stats_resets;
    struct frame transmitted, incoming;
} ec_device_t;

struct ec_master {
    struct list_head datagram_queue;
    unsigned int injection_seq_rt, injection_seq_fsm;
    ec_datagram_t fsm_datagram;
    ec_device_t devices[EC_MAX_NUM_DEVICES];
    uint8_t datagram_index;
    unsigned int debug_level;
    struct { unsigned int timeouts, corrupted, unmatched; } stats;
};

typedef struct {
    struct list_head list;
    ec_datagram_t datagrams[EC_MAX_NUM_DEVICES];
    ec_domain_t *domain;
} ec_datagram_pair_t;

struct ec_domain {
    ec_master_t *master;
    unsigned int expected_working_counter;
    struct list_head datagram_pairs;
    uint16_t working_counter[EC_MAX_NUM_DEVICES];
    unsigned int redundancy_active;
};

static unsigned int ec_master_num_devices(const ec_master_t *master)
{
    (void) master;
    return EC_MAX_NUM_DEVICES;
}

/* No mailbox/EoE path or kernel scheduling in this single-thread fixture. */
static void ec_master_inject_external_datagrams(ec_master_t *master)
{
    (void) master;
}

static void ec_master_update_device_stats(ec_master_t *master)
{
    (void) master;
}

static void ec_log(const char *format, ...)
{
    (void) format;
}

#define EC_MASTER_DBG(master, level, ...) \
    ((void) (master), (void) (level), ec_log(__VA_ARGS__))

static void ec_print_data(const uint8_t *data, size_t size)
{
    (void) data;
    (void) size;
}

static uint8_t *ec_device_tx_data(ec_device_t *device)
{
    return device->transmitted.data;
}

static void ec_device_send(ec_device_t *device, size_t size)
{
    device->transmitted.size = size;
    device->sent_frames++;
}

static void ec_device_clear_stats(ec_device_t *device)
{
    device->stats_resets++;
}

static void ec_master_receive_datagrams(ec_master_t *master, ec_device_t *device,
                                       const uint8_t *frame, size_t size);

static void ec_device_poll(ec_device_t *device)
{
    device->link_state = device->wire_up;
    device->jiffies_poll = jiffies;
#ifdef EC_HAVE_CYCLES
    device->cycles_poll = cycles_now;
#endif
    if (device->incoming.size) {
        ec_master_receive_datagrams(device->master, device, device->incoming.data,
                                    device->incoming.size);
        device->incoming.size = 0;
    }
}

#pragma GCC diagnostic push
/* The exact upstream TX body has a diagnostics-only counter. */
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#include "igh_source.inc"
#pragma GCC diagnostic pop

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "%s:%d: %s failed\n", __func__, __LINE__, #condition); \
        exit(EXIT_FAILURE); \
    } \
} while (0)

enum { PDO_BYTES = 2, EXPECTED_LRW_WKC = 3 };
struct fixture {
    ec_master_t master;
    ec_domain_t domain;
    ec_domain_t second_domain;
    ec_datagram_pair_t pair;
    ec_datagram_pair_t second_pair;
    uint8_t image[PDO_BYTES];
    uint8_t second_image[PDO_BYTES];
};

static void init_domain(ec_domain_t *domain, ec_master_t *master)
{
    domain->master = master;
    INIT_LIST_HEAD(&domain->datagram_pairs);
}

static void add_pdo(ec_domain_t *domain, ec_datagram_pair_t *pair, uint8_t *data,
                    uint8_t type, unsigned int expected)
{
    ec_datagram_t *datagram = &pair->datagrams[0];

    INIT_LIST_HEAD(&datagram->queue);
    INIT_LIST_HEAD(&datagram->sent);
    list_add_tail(&pair->list, &domain->datagram_pairs);
    pair->domain = domain;
    datagram->type = type;
    datagram->data = data;
    datagram->data_size = PDO_BYTES;
    domain->expected_working_counter += expected;
}

static void init_fixture(struct fixture *fixture)
{
    static const struct net_device net_device = { "simulated" };

    memset(fixture, 0, sizeof(*fixture));
    ec_master_init_static();
    INIT_LIST_HEAD(&fixture->master.datagram_queue);
    fixture->master.devices[0].dev = &net_device;
    fixture->master.devices[0].master = &fixture->master;
    fixture->master.devices[0].link_state = 1;
    fixture->master.devices[0].wire_up = 1;
    init_domain(&fixture->domain, &fixture->master);
    init_domain(&fixture->second_domain, &fixture->master);
    add_pdo(&fixture->domain, &fixture->pair, fixture->image, EC_DATAGRAM_LRW,
            EXPECTED_LRW_WKC);
    jiffies = 100;
#ifdef EC_HAVE_CYCLES
    cycles_now = 10000000;
    CHECK(timeout_cycles == 500000);
#else
    CHECK(timeout_jiffies == 1);
#endif
}

static unsigned long deadline_ticks(void)
{
#ifdef EC_HAVE_CYCLES
    return timeout_cycles;
#else
    return timeout_jiffies;
#endif
}

static void advance_clock(unsigned long ticks)
{
#ifdef EC_HAVE_CYCLES
    cycles_now += ticks;
#else
    jiffies += ticks;
#endif
}

static void send_domain(ec_domain_t *domain)
{
    CHECK(ecrt_domain_queue(domain) == 0);
    CHECK(ecrt_master_send(domain->master) == 0);
}

static void set_reply(struct frame *frame, size_t index, uint16_t wkc, uint8_t value)
{
    size_t offset = EC_FRAME_HEADER_SIZE + index *
                    (EC_DATAGRAM_HEADER_SIZE + PDO_BYTES + EC_DATAGRAM_FOOTER_SIZE);
    CHECK(frame->size >= offset + EC_DATAGRAM_HEADER_SIZE + PDO_BYTES +
                        EC_DATAGRAM_FOOTER_SIZE);
    uint8_t *payload = frame->data + offset + EC_DATAGRAM_HEADER_SIZE;
    EC_WRITE_U8(payload, value);
    EC_WRITE_U16(payload + PDO_BYTES, wkc);
}

static void expect_domain(ec_domain_t *domain, unsigned int expected, ec_wc_state_t state)
{
    ec_domain_state_t result;

    CHECK(ecrt_domain_process(domain) == 0);
    CHECK(ecrt_domain_state(domain, &result) == 0);
    CHECK(result.working_counter == expected);
    CHECK(result.wc_state == state);
    CHECK(result.redundancy_active == 0);
}

static void nominal(void)
{
    struct fixture fixture;
    init_fixture(&fixture);
    ec_device_t *device = &fixture.master.devices[0];
    add_pdo(&fixture.domain, &fixture.second_pair, fixture.second_image,
            EC_DATAGRAM_LWR, 1);
    fixture.image[0] = 0x16;
    fixture.second_image[0] = 0x56;
    send_domain(&fixture.domain);
    CHECK(device->sent_frames == 1);
    CHECK(device->transmitted.data[EC_FRAME_HEADER_SIZE + EC_DATAGRAM_HEADER_SIZE] == 0x16);
    CHECK(EC_READ_U16(device->transmitted.data + EC_FRAME_HEADER_SIZE +
                      EC_DATAGRAM_HEADER_SIZE + PDO_BYTES) == 0);
    device->incoming = device->transmitted;
    set_reply(&device->incoming, 0, 3, 0x31);
    set_reply(&device->incoming, 1, 1, 0xff);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    expect_domain(&fixture.domain, 4, EC_WC_COMPLETE);
    CHECK(fixture.image[0] == 0x31);
    CHECK(fixture.second_image[0] == 0x56);
    CHECK(list_empty(&fixture.master.datagram_queue));
}

static void wkc(void)
{
    static const struct { uint16_t count; ec_wc_state_t status; } values[] = {
        {0, EC_WC_ZERO}, {2, EC_WC_INCOMPLETE}, {4, EC_WC_INCOMPLETE},
        {3, EC_WC_COMPLETE},
    };
    struct fixture fixture;
    init_fixture(&fixture);
    ec_device_t *device = &fixture.master.devices[0];

    for (size_t step = 0; step < sizeof(values) / sizeof(values[0]); ++step) {
        uint8_t payload = (uint8_t) (step + 0x40);
        send_domain(&fixture.domain);
        device->incoming = device->transmitted;
        set_reply(&device->incoming, 0, values[step].count, payload);
        CHECK(ecrt_master_receive(&fixture.master) == 0);
        expect_domain(&fixture.domain, values[step].count, values[step].status);
        CHECK(fixture.image[0] == payload);
        CHECK(fixture.pair.datagrams[0].state == EC_DATAGRAM_RECEIVED);
    }
    CHECK(fixture.master.stats.timeouts == 0);
}

static void timeout_and_late(void)
{
    struct fixture fixture;
    init_fixture(&fixture);
    ec_device_t *device = &fixture.master.devices[0];
    fixture.image[0] = 0x11;
    send_domain(&fixture.domain);
    const struct frame late = device->transmitted;
    advance_clock(deadline_ticks() + 1);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    CHECK(fixture.master.stats.timeouts == 1);
    CHECK(fixture.pair.datagrams[0].state == EC_DATAGRAM_TIMED_OUT);
    expect_domain(&fixture.domain, 0, EC_WC_ZERO);

    device->incoming = late;
    set_reply(&device->incoming, 0, EXPECTED_LRW_WKC, 0x81);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    CHECK(fixture.master.stats.unmatched == 1);
    CHECK(fixture.image[0] == 0x11);
    CHECK(list_empty(&fixture.master.datagram_queue));
}

static void poll_before_expiry(void)
{
    struct fixture fixture;
    init_fixture(&fixture);
    ec_device_t *device = &fixture.master.devices[0];
    send_domain(&fixture.domain);
    advance_clock(deadline_ticks());
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    CHECK(fixture.pair.datagrams[0].state == EC_DATAGRAM_SENT);

    advance_clock(1);
    device->incoming = device->transmitted;
    set_reply(&device->incoming, 0, EXPECTED_LRW_WKC, 0x51);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    CHECK(fixture.master.stats.timeouts == 0);
    CHECK(fixture.image[0] == 0x51);
    expect_domain(&fixture.domain, EXPECTED_LRW_WKC, EC_WC_COMPLETE);
}

static void link_restart(void)
{
    struct fixture fixture;
    init_fixture(&fixture);
    ec_device_t *device = &fixture.master.devices[0];
    device->wire_up = 0;
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    send_domain(&fixture.domain);
    CHECK(device->sent_frames == 0);
    CHECK(device->stats_resets == 1);
    CHECK(fixture.pair.datagrams[0].state == EC_DATAGRAM_ERROR);
    CHECK(list_empty(&fixture.master.datagram_queue));
    expect_domain(&fixture.domain, 0, EC_WC_ZERO);

    device->wire_up = 1;
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    send_domain(&fixture.domain);
    device->incoming = device->transmitted;
    set_reply(&device->incoming, 0, EXPECTED_LRW_WKC, 0x61);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    CHECK(device->sent_frames == 1);
    expect_domain(&fixture.domain, EXPECTED_LRW_WKC, EC_WC_COMPLETE);
}

static void requeue(void)
{
    struct fixture fixture;
    init_fixture(&fixture);
    ec_device_t *device = &fixture.master.devices[0];
    fixture.master.datagram_index = UINT8_MAX;
    send_domain(&fixture.domain);
    struct frame previous = device->transmitted;
    CHECK(fixture.pair.datagrams[0].index == UINT8_MAX);
    send_domain(&fixture.domain);
    CHECK(fixture.pair.datagrams[0].index == 0);
    CHECK(fixture.pair.datagrams[0].skip_count == 1);

    device->incoming = previous;
    set_reply(&device->incoming, 0, EXPECTED_LRW_WKC, 0x71);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    CHECK(fixture.master.stats.unmatched == 1);
    CHECK(fixture.master.stats.timeouts == 0);
    CHECK(fixture.pair.datagrams[0].state == EC_DATAGRAM_SENT);
    expect_domain(&fixture.domain, 0, EC_WC_ZERO);

    device->incoming = device->transmitted;
    set_reply(&device->incoming, 0, EXPECTED_LRW_WKC, 0x72);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    CHECK(fixture.image[0] == 0x72);
    expect_domain(&fixture.domain, EXPECTED_LRW_WKC, EC_WC_COMPLETE);
    CHECK(list_empty(&fixture.master.datagram_queue));
}

static void outstanding(void)
{
    struct fixture fixture;
    init_fixture(&fixture);
    ec_device_t *device = &fixture.master.devices[0];
    add_pdo(&fixture.second_domain, &fixture.second_pair, fixture.second_image,
            EC_DATAGRAM_LRW, EXPECTED_LRW_WKC);
    send_domain(&fixture.domain);
    struct frame first = device->transmitted;
    send_domain(&fixture.second_domain);

    device->incoming = device->transmitted;
    set_reply(&device->incoming, 0, EXPECTED_LRW_WKC, 0x42);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    expect_domain(&fixture.domain, 0, EC_WC_ZERO);
    CHECK(fixture.pair.datagrams[0].state == EC_DATAGRAM_SENT);
    expect_domain(&fixture.second_domain, EXPECTED_LRW_WKC, EC_WC_COMPLETE);
    CHECK(fixture.second_image[0] == 0x42);

    device->incoming = first;
    set_reply(&device->incoming, 0, EXPECTED_LRW_WKC, 0x41);
    CHECK(ecrt_master_receive(&fixture.master) == 0);
    expect_domain(&fixture.domain, EXPECTED_LRW_WKC, EC_WC_COMPLETE);
    CHECK(fixture.image[0] == 0x41);
    CHECK(list_empty(&fixture.master.datagram_queue));
}

int main(int argc, char **argv)
{
    static const struct { const char *name; void (*run)(void); } scenarios[] = {
        {"nominal", nominal},
        {"wkc", wkc},
        {"timeout_and_late", timeout_and_late},
        {"poll_before_expiry", poll_before_expiry},
        {"link_restart", link_restart},
        {"requeue", requeue},
        {"outstanding", outstanding},
    };

    if (argc == 2) {
        for (size_t index = 0; index < sizeof(scenarios) / sizeof(scenarios[0]); ++index) {
            if (strcmp(argv[1], scenarios[index].name) == 0) {
                scenarios[index].run();
                printf("PASS %s\n", scenarios[index].name);
                return EXIT_SUCCESS;
            }
        }
    }
    fprintf(stderr, "Run one CTest scenario by name\n");
    return EXIT_FAILURE;
}
