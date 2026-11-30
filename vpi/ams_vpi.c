/*
 * ams_vpi.c — Generic IEEE 1800 VPI bridge for lowercase AMS couplers in Xezim.
 *
 * Auto-discovers all 9 coupler flavors in the elaborated SV hierarchy:
 *   Voltage : l2v_in, r2v_in, v2l_out, v2r_out
 *   Supply  : sup_in
 *   Current : l2i_in, r2i_in, i2l_out, i2r_out
 */

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "vpi_user.h"

#define MAX_COUPLERS 1024
#define MAX_EVENTS   16384
#define MAX_TAGS     16384
#define LINE_BUF_SZ  4096
#define NAME_SZ      512

typedef struct {
  int  id;
  int  is_scalar; /* 1 = logic (vpiScalarVal), 0 = real (vpiRealVal) */
  int  triggers_early_stop;
  char field[32];
} WatchTag;

typedef struct {
  int    id;
  int    is_scalar;
  char   field[32];
  char   val_char;
  double real_val;
} PendingEvent;

typedef struct {
  int       id;
  char      flavor[32];
  char      full_path[NAME_SZ];
  char      spice_node[NAME_SZ];
  char      spice_vss[NAME_SZ];
  char      spice_vdd[NAME_SZ];
  vpiHandle mod;
  /* Writable back-annotation handles (NULL if unused by this flavor) */
  vpiHandle h_out_val;
  vpiHandle h_out_v;
  vpiHandle h_out_i;
  vpiHandle h_out_v_pin;
  vpiHandle h_out_i_sup;
} Coupler;

static int   g_sock = -1;
static FILE *g_rx   = NULL;
static FILE *g_tx   = NULL;

static Coupler      g_couplers[MAX_COUPLERS];
static int          g_num_couplers = 0;

static WatchTag     g_tags[MAX_TAGS];
static int          g_num_tags = 0;

static PendingEvent g_events[MAX_EVENTS];
static int          g_num_events = 0;

static int       g_advancing  = 0;
static int       g_early_stop = 0;
static vpiHandle g_delay_cb   = NULL;

static char scalar_to_char(PLI_INT32 s) {
  switch (s) {
    case vpi0:
    case vpiL:
      return '0';
    case vpi1:
    case vpiH:
      return '1';
    case vpiZ:
      return 'Z';
    default:
      return 'X';
  }
}

static PLI_INT32 char_to_scalar(char c) {
  switch (c) {
    case '0':
    case 'l':
    case 'L':
      return vpi0;
    case '1':
    case 'h':
    case 'H':
      return vpi1;
    case 'z':
    case 'Z':
      return vpiZ;
    default:
      return vpiX;
  }
}

static char read_scalar_member(vpiHandle mod, const char *name, char fallback) {
  vpiHandle h = vpi_handle_by_name((PLI_BYTE8 *)name, mod);
  if (!h) return fallback;
  s_vpi_value v;
  v.format = vpiScalarVal;
  vpi_get_value(h, &v);
  return scalar_to_char(v.value.scalar);
}

static double read_real_member(vpiHandle mod, const char *name, double fallback) {
  vpiHandle h = vpi_handle_by_name((PLI_BYTE8 *)name, mod);
  if (!h) return fallback;
  s_vpi_value v;
  v.format = vpiRealVal;
  vpi_get_value(h, &v);
  return v.value.real;
}

static void read_str_param(vpiHandle mod, const char *name, char *out, size_t out_sz, const char *fallback) {
  vpiHandle h = vpi_handle_by_name((PLI_BYTE8 *)name, mod);
  if (!h) {
    snprintf(out, out_sz, "%s", fallback);
    return;
  }
  s_vpi_value v;
  v.format = vpiStringVal;
  vpi_get_value(h, &v);
  if (v.value.str && v.value.str[0]) {
    snprintf(out, out_sz, "%s", v.value.str);
  } else {
    snprintf(out, out_sz, "%s", fallback);
  }
}

static uint64_t get_sim_time_fs(void) {
  s_vpi_time tm;
  memset(&tm, 0, sizeof(tm));
  tm.type = vpiSimTime;
  vpi_get_time(NULL, &tm);
  return ((uint64_t)tm.high << 32) | (uint64_t)tm.low;
}

static int read_line(char *buf, size_t sz) {
  if (!g_rx) return 0;
  if (!fgets(buf, (int)sz, g_rx)) return 0;
  size_t len = strlen(buf);
  while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) {
    buf[--len] = '\0';
  }
  return 1;
}

static PLI_INT32 on_rw_synch(p_cb_data cb_data);
static PLI_INT32 on_delay_done(p_cb_data cb_data);

static void schedule_rw_synch(uint64_t delay_fs) {
  s_vpi_time tm;
  memset(&tm, 0, sizeof(tm));
  tm.type = vpiSimTime;
  tm.high = (PLI_UINT32)(delay_fs >> 32);
  tm.low  = (PLI_UINT32)(delay_fs & 0xFFFFFFFFu);

  s_cb_data cb;
  memset(&cb, 0, sizeof(cb));
  cb.reason = cbReadWriteSynch;
  cb.cb_rtn = on_rw_synch;
  cb.time   = &tm;
  vpi_register_cb(&cb);
}

static void schedule_after_delay(uint64_t delay_fs) {
  s_vpi_time tm;
  memset(&tm, 0, sizeof(tm));
  tm.type = vpiSimTime;
  tm.high = (PLI_UINT32)(delay_fs >> 32);
  tm.low  = (PLI_UINT32)(delay_fs & 0xFFFFFFFFu);

  s_cb_data cb;
  memset(&cb, 0, sizeof(cb));
  cb.reason = cbAfterDelay;
  cb.cb_rtn = on_delay_done;
  cb.time   = &tm;
  g_delay_cb = vpi_register_cb(&cb);
}

static PLI_INT32 on_signal_change(p_cb_data cb_data) {
  WatchTag *tag = (WatchTag *)cb_data->user_data;
  if (!tag || g_num_events >= MAX_EVENTS) return 0;

  PendingEvent *ev = &g_events[g_num_events++];
  ev->id = tag->id;
  ev->is_scalar = tag->is_scalar;
  snprintf(ev->field, sizeof(ev->field), "%s", tag->field);

  if (tag->is_scalar) {
    ev->val_char = cb_data->value ? scalar_to_char(cb_data->value->value.scalar) : 'X';
    ev->real_val = 0.0;
  } else {
    ev->val_char = '0';
    ev->real_val = cb_data->value ? cb_data->value->value.real : 0.0;
  }

  if (tag->triggers_early_stop && g_advancing && !g_early_stop) {
    g_early_stop = 1;
    schedule_rw_synch(0);
  }
  return 0;
}

static void watch_member(
  vpiHandle mod,
  int id,
  const char *sig_name,
  const char *field_name,
  int is_scalar,
  int triggers_early_stop
) {
  vpiHandle h = vpi_handle_by_name((PLI_BYTE8 *)sig_name, mod);
  if (!h || g_num_tags >= MAX_TAGS) return;

  WatchTag *tag = &g_tags[g_num_tags++];
  tag->id = id;
  tag->is_scalar = is_scalar;
  tag->triggers_early_stop = triggers_early_stop;
  snprintf(tag->field, sizeof(tag->field), "%s", field_name);

  s_vpi_time tm;
  memset(&tm, 0, sizeof(tm));
  tm.type = vpiSuppressTime;

  s_vpi_value val;
  memset(&val, 0, sizeof(val));
  val.format = is_scalar ? vpiScalarVal : vpiRealVal;

  s_cb_data cb;
  memset(&cb, 0, sizeof(cb));
  cb.reason    = cbValueChange;
  cb.cb_rtn    = on_signal_change;
  cb.obj       = h;
  cb.time      = &tm;
  cb.value     = &val;
  cb.user_data = (PLI_BYTE8 *)tag;
  vpi_register_cb(&cb);
}

static int is_coupler_flavor(const char *def) {
  if (!def) return 0;
  return strcmp(def, "l2v_in")  == 0 ||
         strcmp(def, "r2v_in")  == 0 ||
         strcmp(def, "v2l_out") == 0 ||
         strcmp(def, "v2r_out") == 0 ||
         strcmp(def, "sup_in")  == 0 ||
         strcmp(def, "l2i_in")  == 0 ||
         strcmp(def, "r2i_in")  == 0 ||
         strcmp(def, "i2l_out") == 0 ||
         strcmp(def, "i2r_out") == 0;
}

static void register_coupler(vpiHandle mod, const char *flavor) {
  if (g_num_couplers >= MAX_COUPLERS) return;
  int id = g_num_couplers++;
  Coupler *c = &g_couplers[id];
  memset(c, 0, sizeof(*c));

  c->id = id;
  c->mod = mod;
  snprintf(c->flavor, sizeof(c->flavor), "%s", flavor);
  const char *full = vpi_get_str(vpiFullName, mod);
  snprintf(c->full_path, sizeof(c->full_path), "%s", full ? full : flavor);
  read_str_param(mod, "SPICE_NODE", c->spice_node, sizeof(c->spice_node), "node");
  read_str_param(mod, "SPICE_VSS",  c->spice_vss,  sizeof(c->spice_vss),  "0");
  read_str_param(mod, "SPICE_VDD",  c->spice_vdd,  sizeof(c->spice_vdd),  "-");

  if (strcmp(flavor, "l2v_in") == 0) {
    watch_member(mod, id, "__val",    "val",    1, 1);
    watch_member(mod, id, "__vdd",    "vdd",    0, 1);
    watch_member(mod, id, "__vss",    "vss",    0, 1);
    watch_member(mod, id, "__v_x",    "v_x",    0, 1);
    watch_member(mod, id, "__t_rise", "t_rise", 0, 1);
    watch_member(mod, id, "__t_fall", "t_fall", 0, 1);
  } else if (strcmp(flavor, "r2v_in") == 0) {
    watch_member(mod, id, "__v",      "v",      0, 1);
    watch_member(mod, id, "__t_slew", "t_slew", 0, 1);
  } else if (strcmp(flavor, "v2l_out") == 0) {
    c->h_out_val = vpi_handle_by_name((PLI_BYTE8 *)"__val", mod);
    c->h_out_v   = vpi_handle_by_name((PLI_BYTE8 *)"__v",   mod);
    watch_member(mod, id, "__vtt",  "vtt",  0, 1);
    watch_member(mod, id, "__hyst", "hyst", 0, 0);
  } else if (strcmp(flavor, "v2r_out") == 0) {
    c->h_out_v = vpi_handle_by_name((PLI_BYTE8 *)"__v", mod);
    watch_member(mod, id, "__vtt",   "vtt",   0, 1);
    watch_member(mod, id, "__v_tol", "v_tol", 0, 0);
  } else if (strcmp(flavor, "sup_in") == 0) {
    c->h_out_v_pin = vpi_handle_by_name((PLI_BYTE8 *)"__v_pin", mod);
    c->h_out_i_sup = vpi_handle_by_name((PLI_BYTE8 *)"__i_sup", mod);
    watch_member(mod, id, "__en",     "en",     1, 1);
    watch_member(mod, id, "__v_nom",  "v_nom",  0, 1);
    watch_member(mod, id, "__t_ramp", "t_ramp", 0, 1);
    watch_member(mod, id, "__v_min",  "v_min",  0, 0);
    watch_member(mod, id, "__v_max",  "v_max",  0, 0);
    watch_member(mod, id, "__i_tol",  "i_tol",  0, 0);
  } else if (strcmp(flavor, "r2i_in") == 0) {
    watch_member(mod, id, "__i",      "i",      0, 1);
    watch_member(mod, id, "__t_slew", "t_slew", 0, 1);
  } else if (strcmp(flavor, "l2i_in") == 0) {
    watch_member(mod, id, "__val",    "val",    1, 1);
    watch_member(mod, id, "__i_on",   "i_on",   0, 1);
    watch_member(mod, id, "__i_off",  "i_off",  0, 1);
    watch_member(mod, id, "__t_rise", "t_rise", 0, 1);
    watch_member(mod, id, "__t_fall", "t_fall", 0, 1);
  } else if (strcmp(flavor, "i2r_out") == 0) {
    c->h_out_i = vpi_handle_by_name((PLI_BYTE8 *)"__i", mod);
    watch_member(mod, id, "__vtt",   "vtt",   0, 1);
    watch_member(mod, id, "__i_tol", "i_tol", 0, 0);
  } else if (strcmp(flavor, "i2l_out") == 0) {
    c->h_out_val = vpi_handle_by_name((PLI_BYTE8 *)"__val", mod);
    c->h_out_i   = vpi_handle_by_name((PLI_BYTE8 *)"__i",   mod);
    watch_member(mod, id, "__vtt",  "vtt",  0, 1);
    watch_member(mod, id, "__i_ih", "i_ih", 0, 0);
    watch_member(mod, id, "__i_il", "i_il", 0, 0);
  }
}

static void discover_couplers(vpiHandle scope) {
  vpiHandle iter = vpi_iterate(vpiModule, scope);
  if (!iter) return;

  vpiHandle mod;
  while ((mod = vpi_scan(iter)) != NULL) {
    const char *def = vpi_get_str(vpiDefName, mod);
    if (is_coupler_flavor(def)) {
      register_coupler(mod, def);
    } else {
      discover_couplers(mod);
    }
  }
}

static PLI_INT32 on_delay_done(p_cb_data cb_data) {
  (void)cb_data;
  g_delay_cb = NULL;
  g_advancing = 0;
  if (!g_early_stop) {
    schedule_rw_synch(0);
  }
  return 0;
}

static void close_transport(void) {
  if (g_tx) { fclose(g_tx); g_tx = NULL; }
  if (g_rx) { fclose(g_rx); g_rx = NULL; }
  if (g_sock >= 0) { close(g_sock); g_sock = -1; }
}

static void put_scalar(vpiHandle h, char vc) {
  if (!h) return;
  s_vpi_value v;
  v.format = vpiScalarVal;
  v.value.scalar = char_to_scalar(vc);
  vpi_put_value(h, &v, NULL, vpiNoDelay);
}

static void put_real(vpiHandle h, double rv) {
  if (!h) return;
  s_vpi_value v;
  v.format = vpiRealVal;
  v.value.real = rv;
  vpi_put_value(h, &v, NULL, vpiNoDelay);
}

static void handle_command_loop(uint64_t t_now_fs) {
  char line[LINE_BUF_SZ];
  if (!read_line(line, sizeof(line))) {
    close_transport();
    vpi_control(vpiFinish, 0);
    return;
  }

  if (strncmp(line, "PUT ", 4) == 0) {
    int count = atoi(line + 4);
    for (int i = 0; i < count; i++) {
      if (!read_line(line, sizeof(line))) break;
      char kind = 0;
      int id = -1;
      char field[32];
      if (line[0] == 'L') {
        char vc = 'X';
        if (sscanf(line, "%c %d %c", &kind, &id, &vc) == 3 && id >= 0 && id < g_num_couplers) {
          put_scalar(g_couplers[id].h_out_val, vc);
        }
      } else if (line[0] == 'R') {
        double rv = 0.0;
        if (sscanf(line, "%c %d %31s %lf", &kind, &id, field, &rv) == 4 && id >= 0 && id < g_num_couplers) {
          Coupler *c = &g_couplers[id];
          if (strcmp(field, "v") == 0)          put_real(c->h_out_v, rv);
          else if (strcmp(field, "i") == 0)     put_real(c->h_out_i, rv);
          else if (strcmp(field, "v_pin") == 0) put_real(c->h_out_v_pin, rv);
          else if (strcmp(field, "i_sup") == 0) put_real(c->h_out_i_sup, rv);
        }
      }
    }
    schedule_rw_synch(0);
    return;
  }

  if (strncmp(line, "STEP ", 5) == 0) {
    unsigned long long t_target = 0;
    sscanf(line + 5, "%llu", &t_target);
    if ((uint64_t)t_target <= t_now_fs) {
      schedule_rw_synch(0);
    } else {
      g_advancing = 1;
      g_early_stop = 0;
      schedule_after_delay((uint64_t)t_target - t_now_fs);
    }
    return;
  }

  if (strcmp(line, "FINISH") == 0) {
    close_transport();
    vpi_control(vpiFinish, 0);
    return;
  }

  fprintf(stderr, "[ams_vpi] Unknown command: %s\n", line);
  close_transport();
  vpi_control(vpiFinish, 0);
}

static void emit_topology(void) {
  fprintf(g_tx, "TOPOLOGY %d\n", g_num_couplers);
  for (int i = 0; i < g_num_couplers; i++) {
    Coupler *c = &g_couplers[i];
    fprintf(g_tx, "COUPLER %d %s %s %s %s %s",
            c->id, c->flavor, c->full_path, c->spice_node, c->spice_vss, c->spice_vdd);

    if (strcmp(c->flavor, "l2v_in") == 0) {
      fprintf(g_tx,
              " val=%c vdd=%.12g vss=%.12g v_x=%.12g t_rise=%.12g t_fall=%.12g r_out=%.12g r_z=%.12g c_drv=%.12g",
              read_scalar_member(c->mod, "__val", 'X'),
              read_real_member(c->mod, "__vdd", 1.2),
              read_real_member(c->mod, "__vss", 0.0),
              read_real_member(c->mod, "__v_x", 0.6),
              read_real_member(c->mod, "__t_rise", 50e-12),
              read_real_member(c->mod, "__t_fall", 50e-12),
              read_real_member(c->mod, "__r_out", 100.0),
              read_real_member(c->mod, "__r_z", 1e9),
              read_real_member(c->mod, "__c_drv", 0.0));
    } else if (strcmp(c->flavor, "r2v_in") == 0) {
      fprintf(g_tx,
              " v=%.12g t_slew=%.12g r_out=%.12g c_drv=%.12g",
              read_real_member(c->mod, "__v", 0.0),
              read_real_member(c->mod, "__t_slew", 10e-12),
              read_real_member(c->mod, "__r_out", 50.0),
              read_real_member(c->mod, "__c_drv", 0.0));
    } else if (strcmp(c->flavor, "v2l_out") == 0) {
      fprintf(g_tx,
              " vtt=%.12g r_tt=%.12g c_load=%.12g hyst=%.12g",
              read_real_member(c->mod, "__vtt", 0.6),
              read_real_member(c->mod, "__r_tt", 0.0),
              read_real_member(c->mod, "__c_load", 0.0),
              read_real_member(c->mod, "__hyst", 0.0));
    } else if (strcmp(c->flavor, "v2r_out") == 0) {
      fprintf(g_tx,
              " vtt=%.12g r_tt=%.12g c_load=%.12g v_tol=%.12g",
              read_real_member(c->mod, "__vtt", 0.6),
              read_real_member(c->mod, "__r_tt", 0.0),
              read_real_member(c->mod, "__c_load", 0.0),
              read_real_member(c->mod, "__v_tol", 1e-3));
    } else if (strcmp(c->flavor, "sup_in") == 0) {
      fprintf(g_tx,
              " en=%c v_nom=%.12g t_ramp=%.12g r_src=%.12g l_bond=%.12g c_decap=%.12g v_min=%.12g v_max=%.12g i_tol=%.12g",
              read_scalar_member(c->mod, "__en", '1'),
              read_real_member(c->mod, "__v_nom", 1.2),
              read_real_member(c->mod, "__t_ramp", 1e-9),
              read_real_member(c->mod, "__r_src", 5.0),
              read_real_member(c->mod, "__l_bond", 0.0),
              read_real_member(c->mod, "__c_decap", 0.0),
              read_real_member(c->mod, "__v_min", 0.9),
              read_real_member(c->mod, "__v_max", 1.5),
              read_real_member(c->mod, "__i_tol", 1e-6));
    } else if (strcmp(c->flavor, "r2i_in") == 0) {
      fprintf(g_tx,
              " i=%.12g t_slew=%.12g r_out=%.12g c_drv=%.12g",
              read_real_member(c->mod, "__i", 0.0),
              read_real_member(c->mod, "__t_slew", 50e-12),
              read_real_member(c->mod, "__r_out", 1e6),
              read_real_member(c->mod, "__c_drv", 0.0));
    } else if (strcmp(c->flavor, "l2i_in") == 0) {
      fprintf(g_tx,
              " val=%c i_on=%.12g i_off=%.12g t_rise=%.12g t_fall=%.12g r_out=%.12g c_drv=%.12g",
              read_scalar_member(c->mod, "__val", '0'),
              read_real_member(c->mod, "__i_on", 100e-6),
              read_real_member(c->mod, "__i_off", 0.0),
              read_real_member(c->mod, "__t_rise", 50e-12),
              read_real_member(c->mod, "__t_fall", 50e-12),
              read_real_member(c->mod, "__r_out", 1e6),
              read_real_member(c->mod, "__c_drv", 0.0));
    } else if (strcmp(c->flavor, "i2r_out") == 0) {
      fprintf(g_tx,
              " vtt=%.12g r_tt=%.12g c_load=%.12g i_tol=%.12g",
              read_real_member(c->mod, "__vtt", 0.6),
              read_real_member(c->mod, "__r_tt", 0.0),
              read_real_member(c->mod, "__c_load", 0.0),
              read_real_member(c->mod, "__i_tol", 1e-6));
    } else if (strcmp(c->flavor, "i2l_out") == 0) {
      fprintf(g_tx,
              " vtt=%.12g r_tt=%.12g c_load=%.12g i_ih=%.12g i_il=%.12g",
              read_real_member(c->mod, "__vtt", 0.6),
              read_real_member(c->mod, "__r_tt", 0.0),
              read_real_member(c->mod, "__c_load", 0.0),
              read_real_member(c->mod, "__i_ih", 50e-6),
              read_real_member(c->mod, "__i_il", 10e-6));
    }
    fprintf(g_tx, "\n");
  }
  fflush(g_tx);
}

static PLI_INT32 on_startup_settled(p_cb_data cb_data) {
  (void)cb_data;
  if (!g_tx) {
    vpi_control(vpiFinish, 0);
    return 0;
  }
  g_num_events = 0;
  emit_topology();
  handle_command_loop(get_sim_time_fs());
  return 0;
}

static PLI_INT32 on_rw_synch(p_cb_data cb_data) {
  (void)cb_data;
  if (g_delay_cb != NULL) {
    vpi_remove_cb(g_delay_cb);
    g_delay_cb = NULL;
  }
  g_advancing = 0;
  g_early_stop = 0;

  if (!g_tx) {
    vpi_control(vpiFinish, 0);
    return 0;
  }

  uint64_t t_now_fs = get_sim_time_fs();
  fprintf(g_tx, "PAUSED %llu %d\n", (unsigned long long)t_now_fs, g_num_events);
  for (int i = 0; i < g_num_events; i++) {
    PendingEvent *ev = &g_events[i];
    if (ev->is_scalar) {
      fprintf(g_tx, "L %d %s %c\n", ev->id, ev->field, ev->val_char);
    } else {
      fprintf(g_tx, "R %d %s %.12g\n", ev->id, ev->field, ev->real_val);
    }
  }
  fflush(g_tx);
  g_num_events = 0;

  handle_command_loop(t_now_fs);
  return 0;
}

static PLI_INT32 on_start_of_sim(p_cb_data cb_data) {
  (void)cb_data;
  const char *sock_path = getenv("AMS_COSIM_SOCK");
  if (!sock_path || !sock_path[0]) {
    fprintf(stderr, "[ams_vpi] AMS_COSIM_SOCK is not set\n");
    vpi_control(vpiFinish, 0);
    return 0;
  }

  g_sock = socket(AF_UNIX, SOCK_STREAM, 0);
  if (g_sock < 0) {
    perror("[ams_vpi] socket");
    vpi_control(vpiFinish, 0);
    return 0;
  }

  struct sockaddr_un addr;
  memset(&addr, 0, sizeof(addr));
  addr.sun_family = AF_UNIX;
  strncpy(addr.sun_path, sock_path, sizeof(addr.sun_path) - 1);

  if (connect(g_sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
    perror("[ams_vpi] connect");
    close(g_sock);
    g_sock = -1;
    vpi_control(vpiFinish, 0);
    return 0;
  }

  int dup_fd = dup(g_sock);
  g_rx = fdopen(g_sock, "r");
  g_tx = fdopen(dup_fd, "w");
  g_sock = -1;

  discover_couplers(NULL);

  /* Pause at t = 1 fs after all t=0 initial blocks & always_comb UDNs converge. */
  s_vpi_time tm;
  memset(&tm, 0, sizeof(tm));
  tm.type = vpiSimTime;
  tm.high = 0;
  tm.low  = 1;

  s_cb_data cb;
  memset(&cb, 0, sizeof(cb));
  cb.reason = cbAfterDelay;
  cb.cb_rtn = on_startup_settled;
  cb.time   = &tm;
  vpi_register_cb(&cb);
  return 0;
}

static PLI_INT32 on_end_of_sim(p_cb_data cb_data) {
  (void)cb_data;
  if (g_tx) {
    fprintf(g_tx, "DONE\n");
    fflush(g_tx);
  }
  close_transport();
  return 0;
}

static void register_ams_vpi(void) {
  s_cb_data cb;

  memset(&cb, 0, sizeof(cb));
  cb.reason = cbStartOfSimulation;
  cb.cb_rtn = on_start_of_sim;
  vpi_register_cb(&cb);

  memset(&cb, 0, sizeof(cb));
  cb.reason = cbEndOfSimulation;
  cb.cb_rtn = on_end_of_sim;
  vpi_register_cb(&cb);
}

void (*vlog_startup_routines[])(void) = {
  register_ams_vpi,
  0
};
