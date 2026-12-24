/* Loading PPM images: good ones, and headers and data that are not usable */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../libimage/img.h"

static int fails;

static void check(const char *what, const char *header, int bytes, int expect)
{
	char name[] = "test_img_load_XXXXXX";
	int fd = mkstemp(name), width = 0, height = 0, i, ok;
	unsigned short *img;
	FILE *fp;

	if (fd < 0 || !(fp = fdopen(fd, "w"))) {
		printf("FAIL  no temporary file\n");
		exit(1);
	}
	fputs(header, fp);
	for (i = 0; i < bytes; i++)
		fputc(0x80, fp);
	fclose(fp);
	img = load_img(&width, &height, name, 0);
	unlink(name);
	ok = !!img == expect;
	if (ok && img)
		ok = width == 4 && height == 2 && img[0] == 0x8080 && img[23] == 0x8080;
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
	free(img);
}

int main(void)
{
	check("4 x 2 pixels, 8 bits", "P6\n4 2\n255\n", 24, 1);
	check("4 x 2 pixels, 16 bits", "P6\n4 2\n65535\n", 48, 1);
	check("data missing", "P6\n4 2\n255\n", 10, 0);
	check("no size", "P6\nx\n255\n", 24, 0);
	check("no height", "P6\n4\n255\n", 24, 0);
	check("no pixels", "P6\n0 2\n255\n", 24, 0);
	check("negative width and height", "P6\n-4 -2\n255\n", 24, 0);
	check("more bytes than an int counts", "P6\n65536 65537\n255\n", 400000, 0);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
