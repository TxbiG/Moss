#include <Moss/Moss_stdinc.h>


using AllocateFunction = void *(*)(size_t inSize);
using ReallocateFunction = void *(*)(void *inBlock, size_t inOldSize, size_t inNewSize);
using FreeFunction = void (*)(void *inBlock);

// Aligned memory allocation
using AlignedAllocateFunction = void *(*)(size_t inSize, size_t inAlignment);
using AlignedFreeFunction = void (*)(void *inBlock);

AllocateFunction Allocate = nullptr;
ReallocateFunction Reallocate = nullptr;
FreeFunction Free = nullptr;
AlignedAllocateFunction AlignedAllocate = nullptr;
AlignedFreeFunction AlignedFree = nullptr;

void RegisterDefaultAllocator() {
	Allocate = AllocateImpl;
	Reallocate = ReallocateImpl;
	Free = FreeImpl;
	AlignedAllocate = AlignedAllocateImpl;
	AlignedFree = AlignedFreeImpl;
}






MOSS_INLINE int64_t Moss_GetFileTimeStamp(const char* filepath) {
    if (!filepath) return -1;
    struct stat fileStat = {};
    if (stat(filepath, &fileStat) != 0) { return -1; }
    return static_cast<int64_t>(fileStat.st_mtime);
}

MOSS_INLINE bool Moss_FileExists(const char* filepath) {
    if (!filepath) return false;
    FILE* file = fopen(filepath, "rb");
    if (!file) return false;
    fclose(file);
    return true;
}

MOSS_INLINE int64_t Moss_GetFileSize(const char* filepath) {
    if (!filepath) return -1;
    FILE* file = fopen(filepath, "rb");
    if (!file) return -1;

    if (fseek(file, 0, SEEK_END) != 0) { fclose(file); return -1; }

    long size = ftell(file);
    fclose(file);
    return (size < 0) ? -1 : static_cast<int64_t>(size);
}

// Reads file into a caller-supplied buffer of size >= fileSize + 1
MOSS_INLINE char* Moss_FileReadBinary(const char* filepath, size_t* outFileSize, char* buffer, size_t capacity) {
    if (outFileSize)
        *outFileSize = 0;

    if (!filepath || !buffer)
        return nullptr;

    FILE* file = fopen(filepath, "rb");

    if (!file)
        return nullptr;

    if (fseek(file, 0, SEEK_END) != 0) { fclose(file); return nullptr; }

    long rawSize = ftell(file);

    if (rawSize < 0) { fclose(file); return nullptr; }

    if (fseek(file, 0, SEEK_SET) != 0) { fclose(file); return nullptr; }

    const size_t size = static_cast<size_t>(rawSize);

    if (size > capacity) {
        fclose(file);
        return nullptr;
    }

    const size_t bytesRead = fread(buffer, 1, size, file);

    const bool readSucceeded = bytesRead == size;
    const bool closeSucceeded = fclose(file) == 0;

    if (!readSucceeded || !closeSucceeded)
        return nullptr;

    if (outFileSize)
        *outFileSize = bytesRead;

    return buffer;
}
MOSS_INLINE char* Moss_FileReadBinary(const char* filepath, size_t* outFileSize, Moss_BumpAlloc* alloc) {
    if (outFileSize)
        *outFileSize = 0;

    if (!filepath || !alloc || !alloc->buffer)
        return nullptr;

    const int64_t fileSize = Moss_GetFileSize(filepath);

    if (fileSize < 0 || static_cast<uint64_t>(fileSize) > SIZE_MAX)
        return nullptr;

    const size_t allocationSize = fileSize > 0 ? static_cast<size_t>(fileSize) : 1;

    const size_t previousOffset = alloc->offset;

    char* buffer = Moss_AllocateBumpAlloc(alloc, allocationSize, alignof(char));

    if (!buffer)
        return nullptr;

    char* result = Moss_FileReadBinary(filepath, outFileSize, buffer, allocationSize);

    if (!result)
        alloc->offset = previousOffset;

    return result;
}


MOSS_INLINE char* Moss_FileReadText(const char* filepath, size_t* outFileSize, char* buffer, size_t capacity) {
    if (outFileSize)
        *outFileSize = 0;

    if (!filepath || !buffer || capacity == 0)
        return nullptr;

    size_t bytesRead = 0;

    if (!Moss_FileReadBinary(filepath, &bytesRead, buffer, capacity - 1)) { return nullptr; }

    buffer[bytesRead] = '\0';

    if (outFileSize)
        *outFileSize = bytesRead;

    return buffer;
}

// Overload using Moss_BumpAlloc
MOSS_INLINE char* Moss_FileRead(const char* filepath, size_t* outFileSize, Moss_BumpAlloc* alloc) {
    if (outFileSize)
        *outFileSize = 0;

    if (!filepath || !alloc || !alloc->buffer)
        return nullptr;

	const int64_t fileSize = Moss_GetFileSize(filepath);

	if (fileSize < 0 || static_cast<uint64_t>(fileSize) >= SIZE_MAX)
        return nullptr;

    const size_t capacity = static_cast<size_t>(fileSize) + 1;
    const size_t previousOffset = alloc->offset;

    char* buffer = Moss_AllocateBumpAlloc(alloc, capacity, alignof(char));

    if (!buffer)
        return nullptr;

    char* result = Moss_FileReadText(filepath, outFileSize, buffer, capacity);

    if (!result)
        alloc->offset = previousOffset;

    return result;
}

MOSS_INLINE char* Moss_FileReadText(const char* filepath, size_t* outFileSize, Moss_BumpAlloc* alloc) {
    if (outFileSize) { *outFileSize = 0; }

    if (!filepath || !alloc) { return nullptr; }

    const int64_t fileSize = Moss_GetFileSize(filepath);

    if (fileSize < 0 || static_cast<uint64_t>(fileSize) >= SIZE_MAX) { return nullptr; }

    const size_t capacity = static_cast<size_t>(fileSize) + 1;
    const size_t previousOffset = alloc->offset;

    char* buffer = static_cast<char*>(Moss_AllocateBumpAlloc(alloc, capacity, 16));

    if (!buffer)
        return nullptr;

    char* result = Moss_FileReadText(filepath, outFileSize, buffer, capacity);

    if (!result) { alloc->offset = previousOffset; }

    return result;
}

MOSS_INLINE bool Moss_FileWrite(const char* filepath, const void* buffer, size_t size) {
    if (!filepath || (!buffer && size > 0)) return false;

    FILE* file = fopen(filepath, "wb");

    if (!file)
        return false;

    const size_t written = fwrite(buffer, 1, size, file);

    const bool writeSucceeded = written == size;
    const bool closeSucceeded = fclose(file) == 0;

    return writeSucceeded && closeSucceeded;
}

MOSS_INLINE bool Moss_CopyFile(const char* srcPath, const char* dstPath, Moss_BumpAlloc* alloc) {
	if (!srcPath || !dstPath || !alloc || !alloc->buffer)
        return false;

    const size_t previousOffset = alloc->offset;
    size_t fileSize = 0;
    char* data = Moss_FileReadBinary(srcPath, &fileSize, alloc);

    if (!data)
        return false;

    const bool success = Moss_FileWrite(dstPath, data, fileSize);

    // Release temporary allocation.
    alloc->offset = previousOffset;

    return success;
}