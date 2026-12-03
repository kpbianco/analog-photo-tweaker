#include <stddef.h>

void *memcpy(void *destination, const void *source, size_t length)
{
 unsigned char *dst = destination;
 const unsigned char *src = source;
 while (length-- != 0u) *dst++ = *src++;
 return destination;
}

void *memmove(void *destination, const void *source, size_t length)
{
 unsigned char *dst = destination;
 const unsigned char *src = source;
 if (dst < src) {
  while (length-- != 0u) *dst++ = *src++;
 } else if (dst > src) {
  dst += length;
  src += length;
  while (length-- != 0u) *--dst = *--src;
 }
 return destination;
}

void *memset(void *destination, int value, size_t length)
{
 unsigned char *dst = destination;
 while (length-- != 0u) *dst++ = (unsigned char)value;
 return destination;
}

int memcmp(const void *left, const void *right, size_t length)
{
 const unsigned char *a = left;
 const unsigned char *b = right;
 while (length-- != 0u) {
  if (*a != *b) return *a < *b ? -1 : 1;
  ++a;
  ++b;
 }
 return 0;
}

size_t strlen(const char *text)
{
 size_t length = 0;
 while (text[length] != '\0') ++length;
 return length;
}
