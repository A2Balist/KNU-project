/*
 * json_mini.h - 판단 모듈과 주고받는 한 줄짜리 JSON 객체를 읽고 쓰는 최소 도구
 * 중첩 없는 객체만 다룬다: {"cmd":"move","dist_mm":1000,"speed_mmps":200,"id":7}
 */
#ifndef JSON_MINI_H
#define JSON_MINI_H

#include <stddef.h>

typedef struct {
  char   key[32];
  int    is_str;      /* 1: 문자열, 0: 숫자·true·false·null */
  char   str[128];    /* 문자열 값 (이스케이프 풀린 상태) */
  double num;         /* 숫자 값 (true = 1, false·null = 0) */
  char   raw[128];    /* 원래 글자 그대로 (id를 그대로 돌려줄 때 사용) */
} jkv_t;

typedef struct {
  jkv_t kv[40];
  int   n;
} jobj_t;

int          json_parse_flat(const char *s, jobj_t *o);         /* 0 = 성공, -1 = 형식 오류 */
const jkv_t *json_get(const jobj_t *o, const char *key);        /* 없으면 NULL */
int          json_num(const jobj_t *o, const char *key, double *out);   /* 숫자면 1 */
const char  *json_str(const jobj_t *o, const char *key);        /* 문자열이면 값, 아니면 NULL */
size_t       json_escape(char *out, size_t cap, const char *in, size_t len);   /* 따옴표 없이 이스케이프 */

#endif
