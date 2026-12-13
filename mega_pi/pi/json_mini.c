/*
 * json_mini.c - 중첩 없는 JSON 객체 한 줄 읽기·쓰기
 */
#include "json_mini.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *skip_ws(const char *p) {
  while (*p && isspace((unsigned char)*p)) p++;
  return p;
}

/* "..." 를 읽어 out에 담고, 끝난 다음 위치를 돌려준다 (실패 NULL) */
static const char *read_string(const char *p, char *out, size_t cap) {
  if (*p != '"') return NULL;
  p++;
  size_t n = 0;
  while (*p && *p != '"') {
    char c = *p++;
    if (c == '\\') {
      char e = *p++;
      switch (e) {
        case 'n': c = '\n'; break;
        case 't': c = '\t'; break;
        case 'r': c = '\r'; break;
        case 'b': c = '\b'; break;
        case 'f': c = '\f'; break;
        case 'u':                                     /* \uXXXX: ASCII만 그대로, 나머지는 ? */
          if (strlen(p) < 4) return NULL;
          { char h[5] = { p[0], p[1], p[2], p[3], 0 }; long v = strtol(h, NULL, 16); c = (v > 0 && v < 128) ? (char)v : '?'; }
          p += 4;
          break;
        case 0: return NULL;
        default: c = e; break;                        /* \" \\ \/ */
      }
    }
    if (n + 1 < cap) out[n++] = c;
  }
  if (*p != '"') return NULL;
  out[n] = 0;
  return p + 1;
}

int json_parse_flat(const char *s, jobj_t *o) {
  o->n = 0;
  const char *p = skip_ws(s);
  if (*p != '{') return -1;
  p = skip_ws(p + 1);
  if (*p == '}') return 0;
  for (;;) {
    if (o->n >= (int)(sizeof(o->kv) / sizeof(o->kv[0]))) return -1;
    jkv_t *kv = &o->kv[o->n];
    memset(kv, 0, sizeof(*kv));
    p = read_string(p, kv->key, sizeof(kv->key));
    if (!p) return -1;
    p = skip_ws(p);
    if (*p != ':') return -1;
    p = skip_ws(p + 1);
    const char *start = p;
    if (*p == '"') {
      p = read_string(p, kv->str, sizeof(kv->str));
      if (!p) return -1;
      kv->is_str = 1;
    } else if (!strncmp(p, "true", 4))  { kv->num = 1; p += 4; }
    else if (!strncmp(p, "false", 5))   { kv->num = 0; p += 5; }
    else if (!strncmp(p, "null", 4))    { kv->num = 0; p += 4; }
    else {
      char *end;
      kv->num = strtod(p, &end);
      if (end == p) return -1;
      p = end;
    }
    size_t rl = (size_t)(p - start);
    if (rl >= sizeof(kv->raw)) rl = sizeof(kv->raw) - 1;
    memcpy(kv->raw, start, rl);
    kv->raw[rl] = 0;
    o->n++;
    p = skip_ws(p);
    if (*p == ',') { p = skip_ws(p + 1); continue; }
    if (*p == '}') return 0;
    return -1;
  }
}

const jkv_t *json_get(const jobj_t *o, const char *key) {
  for (int i = 0; i < o->n; i++)
    if (!strcmp(o->kv[i].key, key)) return &o->kv[i];
  return NULL;
}

int json_num(const jobj_t *o, const char *key, double *out) {
  const jkv_t *kv = json_get(o, key);
  if (!kv || kv->is_str) return 0;
  *out = kv->num;
  return 1;
}

const char *json_str(const jobj_t *o, const char *key) {
  const jkv_t *kv = json_get(o, key);
  return (kv && kv->is_str) ? kv->str : NULL;
}

/* 바르게 이어진 UTF-8 글자의 길이 (1~4), 깨졌으면 0 */
static size_t utf8_len(const unsigned char *p, size_t left) {
  size_t need = p[0] < 0x80 ? 1 : (p[0] & 0xE0) == 0xC0 ? 2 : (p[0] & 0xF0) == 0xE0 ? 3 : (p[0] & 0xF8) == 0xF0 ? 4 : 0;
  if (!need || need > left || (need > 1 && p[0] < 0xC2)) return 0;
  for (size_t k = 1; k < need; k++) if ((p[k] & 0xC0) != 0x80) return 0;
  return need;
}

size_t json_escape(char *out, size_t cap, const char *in, size_t len) {
  size_t n = 0;
  for (size_t i = 0; i < len && n + 7 < cap; i++) {
    unsigned char c = (unsigned char)in[i];
    if (c == '"' || c == '\\') { out[n++] = '\\'; out[n++] = (char)c; }
    else if (c == '\n') { out[n++] = '\\'; out[n++] = 'n'; }
    else if (c < 0x20) n += (size_t)snprintf(out + n, cap - n, "\\u%04x", c);
    else if (c < 0x80) out[n++] = (char)c;
    else {                                            /* UTF-8 한글은 그대로, 깨진 바이트는 ? (받는 쪽 UTF-8 해석 오류 방지) */
      size_t k = utf8_len((const unsigned char *)in + i, len - i);
      if (!k) { out[n++] = '?'; continue; }
      if (n + k + 7 >= cap) break;
      memcpy(out + n, in + i, k);
      n += k;
      i += k - 1;
    }
  }
  out[n] = 0;
  return n;
}
