#pragma once
// Match this checkout's NuttX field names/types, including the high-water mark.
struct mallinfo {
	int arena;
	int ordblks;
	int aordblks;
	int mxordblk;
	int uordblks;
	int fordblks;
	int usmblks;
};
struct mallinfo mallinfo();
