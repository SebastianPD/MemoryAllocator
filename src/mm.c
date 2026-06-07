/*
 * mm.c - Implicit free list malloc implementation using boundary tags.
 *
 * Each block has a 4-byte header and a 4-byte footer, both storing
 * (block_size | alloc_bit).  The heap is organised as:
 *
 *   [4-byte alignment padding]
 *   [8-byte prologue block: hdr(8|1) + ftr(8|1)]
 *   [... free and allocated blocks ...]
 *   [4-byte epilogue header: (0|1)]
 *
 * heap_listp always points to the payload area between the prologue
 * header and footer (i.e. prologue_ftr == heap_listp - WSIZE).
 *
 * Allocation strategy: first-fit.
 * Coalescing: immediate, 4-case boundary-tag coalescing on every free.
 */
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include <unistd.h>
#include <string.h>

#include "mm.h"
#include "memlib.h"

/* ------------------------------------------------------------------ */
/* Basic constants and macros                                          */
/* ------------------------------------------------------------------ */

#define WSIZE       4           /* word / header / footer size (bytes) */
#define DSIZE       8           /* double word size (bytes)            */
#define CHUNKSIZE   (1 << 12)   /* extend heap by this amount (bytes)  */

#define MAX(x, y)   ((x) > (y) ? (x) : (y))

/* Pack a size and allocated bit into a word */
#define PACK(size, alloc)   ((size) | (alloc))

/* Read and write a word at address p */
#define GET(p)          (*(unsigned int *)(p))
#define PUT(p, val)     (*(unsigned int *)(p) = (val))

/* Read the size and allocated fields from address p */
#define GET_SIZE(p)     (GET(p) & ~0x7)
#define GET_ALLOC(p)    (GET(p) & 0x1)

/* Given block ptr bp, compute address of its header and footer */
#define HDRP(bp)    ((char *)(bp) - WSIZE)
#define FTRP(bp)    ((char *)(bp) + GET_SIZE(HDRP(bp)) - DSIZE)

/* Given block ptr bp, compute address of next and previous blocks */
#define NEXT_BLKP(bp)   ((char *)(bp) + GET_SIZE(HDRP(bp)))
#define PREV_BLKP(bp)   ((char *)(bp) - GET_SIZE((char *)(bp) - DSIZE))

/* ------------------------------------------------------------------ */
/* Global variables                                                    */
/* ------------------------------------------------------------------ */

static char *heap_listp = NULL;   /* pointer into the prologue block */

/* ------------------------------------------------------------------ */
/* Static helper prototypes                                            */
/* ------------------------------------------------------------------ */

static void *coalesce(void *bp);
static void *extend_heap(size_t words);
static void *find_fit(size_t asize);
static void  place(void *bp, size_t asize);

/* ------------------------------------------------------------------ */
/* coalesce - merge bp with free adjacent blocks (4-case)             */
/* ------------------------------------------------------------------ */
static void *coalesce(void *bp)
{
    size_t prev_alloc = GET_ALLOC(FTRP(PREV_BLKP(bp)));
    size_t next_alloc = GET_ALLOC(HDRP(NEXT_BLKP(bp)));
    size_t size       = GET_SIZE(HDRP(bp));

    if (prev_alloc && next_alloc) {
        /* Case 1: both neighbours allocated – nothing to merge */
        return bp;
    }
    else if (prev_alloc && !next_alloc) {
        /* Case 2: next block is free */
        size += GET_SIZE(HDRP(NEXT_BLKP(bp)));
        PUT(HDRP(bp),          PACK(size, 0));
        PUT(FTRP(bp),          PACK(size, 0));
    }
    else if (!prev_alloc && next_alloc) {
        /* Case 3: previous block is free */
        size += GET_SIZE(HDRP(PREV_BLKP(bp)));
        PUT(FTRP(bp),          PACK(size, 0));
        PUT(HDRP(PREV_BLKP(bp)), PACK(size, 0));
        bp = PREV_BLKP(bp);
    }
    else {
        /* Case 4: both neighbours are free */
        size += GET_SIZE(HDRP(PREV_BLKP(bp))) +
                GET_SIZE(FTRP(NEXT_BLKP(bp)));
        PUT(HDRP(PREV_BLKP(bp)), PACK(size, 0));
        PUT(FTRP(NEXT_BLKP(bp)), PACK(size, 0));
        bp = PREV_BLKP(bp);
    }
    return bp;
}

/* ------------------------------------------------------------------ */
/* extend_heap - grow the heap by `words` words                       */
/* ------------------------------------------------------------------ */
static void *extend_heap(size_t words)
{
    char  *bp;
    size_t size;

    /* Allocate an even number of words to maintain alignment */
    size = (words % 2) ? (words + 1) * WSIZE : words * WSIZE;

    if ((long)(bp = mem_sbrk((int)size)) == -1)
        return NULL;

    /* Initialise free block header/footer and the new epilogue */
    PUT(HDRP(bp),          PACK(size, 0));   /* free block header      */
    PUT(FTRP(bp),          PACK(size, 0));   /* free block footer      */
    PUT(HDRP(NEXT_BLKP(bp)), PACK(0, 1));   /* new epilogue header    */

    return coalesce(bp);
}

/* ------------------------------------------------------------------ */
/* find_fit - first-fit search of the implicit free list              */
/* ------------------------------------------------------------------ */
static void *find_fit(size_t asize)
{
    void *bp;

    for (bp = heap_listp; GET_SIZE(HDRP(bp)) > 0; bp = NEXT_BLKP(bp)) {
        if (!GET_ALLOC(HDRP(bp)) && (asize <= GET_SIZE(HDRP(bp))))
            return bp;
    }
    return NULL;   /* no fit found */
}

/* ------------------------------------------------------------------ */
/* place - place asize bytes at bp, splitting if possible             */
/* ------------------------------------------------------------------ */
static void place(void *bp, size_t asize)
{
    size_t csize = GET_SIZE(HDRP(bp));

    if ((csize - asize) >= (2 * DSIZE)) {
        /* Split: allocate asize bytes, leave remainder as free block */
        PUT(HDRP(bp), PACK(asize, 1));
        PUT(FTRP(bp), PACK(asize, 1));
        bp = NEXT_BLKP(bp);
        PUT(HDRP(bp), PACK(csize - asize, 0));
        PUT(FTRP(bp), PACK(csize - asize, 0));
    } else {
        /* Consume the whole block */
        PUT(HDRP(bp), PACK(csize, 1));
        PUT(FTRP(bp), PACK(csize, 1));
    }
}

/* ------------------------------------------------------------------ */
/* mm_init - initialise the malloc package                            */
/* ------------------------------------------------------------------ */
int mm_init(void)
{
    /* Create the initial empty heap: padding + prologue + epilogue */
    if ((heap_listp = mem_sbrk(4 * WSIZE)) == (void *)-1)
        return -1;

    PUT(heap_listp,                    0);              /* alignment padding */
    PUT(heap_listp + (1 * WSIZE), PACK(DSIZE, 1));     /* prologue header   */
    PUT(heap_listp + (2 * WSIZE), PACK(DSIZE, 1));     /* prologue footer   */
    PUT(heap_listp + (3 * WSIZE), PACK(0,     1));     /* epilogue header   */

    /* heap_listp points between the prologue hdr and ftr */
    heap_listp += (2 * WSIZE);

    /* Extend the empty heap with an initial free block */
    if (extend_heap(CHUNKSIZE / WSIZE) == NULL)
        return -1;

    return 0;
}

/* ------------------------------------------------------------------ */
/* mm_malloc - allocate at least `size` payload bytes                 */
/* ------------------------------------------------------------------ */
void *mm_malloc(size_t size)
{
    size_t asize;       /* adjusted block size (includes hdr + ftr)   */
    size_t extendsize;  /* amount to extend heap if no fit found       */
    char  *bp;

    if (size == 0)
        return NULL;

    /* Adjust size to include overhead and satisfy alignment */
    if (size <= DSIZE)
        asize = 2 * DSIZE;                          /* minimum block size  */
    else
        asize = DSIZE * ((size + DSIZE + (DSIZE - 1)) / DSIZE);

    /* Search the free list for a fit */
    if ((bp = find_fit(asize)) != NULL) {
        place(bp, asize);
        return bp;
    }

    /* No fit found – extend the heap */
    extendsize = MAX(asize, CHUNKSIZE);
    if ((bp = extend_heap(extendsize / WSIZE)) == NULL)
        return NULL;

    place(bp, asize);
    return bp;
}

/* ------------------------------------------------------------------ */
/* mm_free - free the block pointed to by ptr                         */
/* ------------------------------------------------------------------ */
void mm_free(void *ptr)
{
    if (ptr == NULL)
        return;

    size_t size = GET_SIZE(HDRP(ptr));

    PUT(HDRP(ptr), PACK(size, 0));
    PUT(FTRP(ptr), PACK(size, 0));
    coalesce(ptr);
}

/* ------------------------------------------------------------------ */
/* mm_realloc - resize the block at ptr to at least `size` bytes      */
/* ------------------------------------------------------------------ */
void *mm_realloc(void *ptr, size_t size)
{
    void  *newptr;
    size_t oldsize;

    /* Equivalent to malloc(size) */
    if (ptr == NULL)
        return mm_malloc(size);

    /* Equivalent to free(ptr) */
    if (size == 0) {
        mm_free(ptr);
        return NULL;
    }

    newptr = mm_malloc(size);
    if (newptr == NULL)
        return NULL;

    /* Copy only as many bytes as the smaller of old and new payloads */
    oldsize = GET_SIZE(HDRP(ptr)) - DSIZE;   /* subtract hdr + ftr overhead */
    if (size < oldsize)
        oldsize = size;
    memcpy(newptr, ptr, oldsize);

    mm_free(ptr);
    return newptr;
}














