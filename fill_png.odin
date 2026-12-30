// Build with: odin build fill_png.odin -file -o:speed
// Run with:   fill_png.exe image.png [sor|idw]
package main

import "base:runtime"
import "core:c"
import "core:fmt"
import "core:os"
import "core:simd"
import "core:strings"
import win32 "core:sys/windows"
import stbi "vendor:stb/image"

Pixel :: [4]u8 // RGBA
Method :: enum {SOR, IDW}

Blend :: struct {
	sum:         [4]u64,
	weight:      u64,
	denominator: u64,
}

add_sample :: proc(blend: ^Blend, pixel: Pixel, distance: int) {
	// Add pixel/distance and 1/distance with a shared denominator.
	// It cancels in the final division, keeping half-way rounding exact.
	d := u64(distance)
	for channel in 0..<4 {
		blend.sum[channel] = blend.sum[channel] * d + u64(pixel[channel]) * blend.denominator
	}
	blend.weight = blend.weight * d + blend.denominator
	blend.denominator *= d
}

fill_idw :: proc(src: []Pixel, width, height: int) -> []Pixel {
	dst := make([]Pixel, len(src))
	copy(dst, src)

	// Remember the nearest source on each side of a transparent run.
	// The right and bottom searches only move forward, so the entire
	// image takes O(width * height) time and O(width) extra bookkeeping.
	above := make([]int, width)
	below := make([]int, width)
	defer delete(above)
	defer delete(below)
	for &y in above {
		y = -1
	}

	for y in 0..<height {
		row := y * width
		left, right := -1, 0
		for x in 0..<width {
			i := row + x
			if src[i][3] != 0 {
				left = x
				above[x] = y
				continue
			}

			if right <= x {
				right = x + 1
				for right < width && src[row + right][3] == 0 {
					right += 1
				}
			}
			if below[x] <= y {
				below[x] = y + 1
				for below[x] < height && src[below[x] * width + x][3] == 0 {
					below[x] += 1
				}
			}

			blend := Blend{denominator = 1}
			if left >= 0 {
				add_sample(&blend, src[row + left], x - left)
			}
			if right < width {
				add_sample(&blend, src[row + right], right - x)
			}
			if above[x] >= 0 {
				add_sample(&blend, src[above[x] * width + x], y - above[x])
			}
			if below[x] < height {
				add_sample(&blend, src[below[x] * width + x], below[x] - y)
			}

			// Without a source in any direction, keep the original pixel.
			if blend.weight > 0 {
				for channel in 0..<4 {
					dst[i][channel] = u8((blend.sum[channel] + blend.weight / 2) / blend.weight)
				}
			}
		}
	}
	return dst
}

Color :: #simd[4]f64

// Each checkerboard pass reads only the opposite parity. The second pass
// sees the first pass's new values, as required by in-place SOR.
sor_sweep :: proc(src: []Pixel, values: []Color, width, height: int, omega: f64) -> f64 {
	peak: Color
	for parity in 0..<2 {
		for y in 0..<height {
			for x := (y + parity) % 2; x < width; x += 2 {
				i := y * width + x
				if src[i][3] != 0 {
					continue // The original alpha channel is the fixed mask.
				}

				avg: Color
				if x > 0 && x+1 < width && y > 0 && y+1 < height {
					avg = ((values[i-1] + values[i+1]) + (values[i-width] + values[i+width])) * 0.25
				} else {
					// At edges only count neighbors inside the image.
					count: f64
					if x > 0        { avg += values[i-1];     count += 1 }
					if x+1 < width  { avg += values[i+1];     count += 1 }
					if y > 0        { avg += values[i-width]; count += 1 }
					if y+1 < height { avg += values[i+width]; count += 1 }
					avg /= count
				}

				delta := (avg - values[i]) * omega
				values[i] += delta
				peak = simd.max(peak, simd.abs(delta))
			}
		}
	}
	return simd.reduce_max(peak)
}

smooth_sor :: proc(src, dst: []Pixel, width, height: int) {
	fixed := 0
	for p in src {
		if p[3] != 0 { fixed += 1 }
	}
	if fixed == 0 || fixed == len(src) {
		return // No color to propagate, or no holes to fill.
	}

	// IDW can miss pixels whose row AND column contain no fixed color.
	// Interpolate those runs between seeds, ignoring hidden RGB in the PNG.
	// Every row contains at least one IDW seed if any fixed pixel exists.
	values := make([]Color, len(src))
	defer delete(values)
	for y in 0..<height {
		row := y * width
		prev := row - 1
		for i in row..<row+width {
			p := dst[i]
			if p[3] == 0 { continue }
			values[i] = Color{f64(p[0]), f64(p[1]), f64(p[2]), f64(p[3])}
			for j in prev+1..<i {
				if prev < row {
					values[j] = values[i]
				} else {
					t := f64(j-prev) / f64(i-prev)
					values[j] = values[prev] + (values[i] - values[prev]) * t
				}
			}
			prev = i
		}
		for i in prev+1..<row+width {
			values[i] = values[prev]
		}
	}

	// Start at 1.9 for small holes. Increase the relaxation factor toward
	// 2 for large, slow-changing regions while keeping the full pixel grid.
	size := max(width, height)
	limit := max(512, 32 * size)
	omega: f64 = 1.9
	next_step := 128
	stable := 0
	for pass in 1..=limit {
		change := sor_sweep(src, values, width, height, omega)
		if change < min(0.0005, 0.02 * (2.0 - omega)) {
			stable += 1
			if stable == 8 { break }
		} else {
			stable = 0
		}
		if pass == next_step {
			omega = max(omega, min(1.0 + omega * 0.5, 2.0 - 1.5 / f64(size)))
			next_step *= 2
		}
		if pass == limit {
			fmt.eprintfln("Warning: reached %d SOR sweeps before convergence.", limit)
		}
	}

	// Finish with an ordinary neighbor average to settle small oscillations.
	sor_sweep(src, values, width, height, 1)
	// Over-relaxation can temporarily overshoot. Clamp only at output.
	for p, i in src {
		if p[3] == 0 {
			color := transmute([4]f64)values[i]
			for c in 0..<4 {
				dst[i][c] = u8(clamp(color[c] + 0.5, 0, 255))
			}
		}
	}
}

// Use Odin's file APIs for Unicode paths and to detect failed writes.
Output :: struct {
	file: ^os.File,
	ok:   bool,
}

write_chunk :: proc "c" (user, data: rawptr, size: c.int) {
	context = runtime.default_context()
	out := cast(^Output)user
	if out.ok {
		n, err := os.write(out.file, (cast([^]byte)data)[:size])
		out.ok = err == nil && n == int(size)
	}
}

process_png :: proc(path: string, method: Method) -> bool {
	data, err := os.read_entire_file(path, context.allocator)
	if err != nil {
		fmt.eprintfln("Cannot read %q (%v).", path, err)
		return false
	}
	defer delete(data)
	if len(data) < 8 || string(data[:8]) != "\x89PNG\r\n\x1a\n" {
		fmt.eprintln("The file does not have a PNG signature.")
		return false
	}
	if len(data) > int(max(c.int)) {
		fmt.eprintln("The PNG is too large for stb_image.")
		return false
	}

	width, height, channels: c.int
	raw := stbi.load_from_memory(raw_data(data), c.int(len(data)), &width, &height, &channels, 4)
	if raw == nil {
		fmt.eprintfln("Cannot decode PNG (%s).", stbi.failure_reason())
		return false
	}
	defer stbi.image_free(raw)
	src := (cast([^]Pixel)raw)[:int(width) * int(height)]
	dst := fill_idw(src, int(width), int(height))
	defer delete(dst)
	if method == .SOR {
		smooth_sor(src, dst, int(width), int(height))
	}

	stem := path
	if len(path) >= 4 && strings.equal_fold(path[len(path)-4:], ".png") {
		stem = path[:len(path)-4]
	}
	output_path := fmt.tprintf("%s_filled.png", stem)
	file, open_err := os.create(output_path)
	if open_err != nil {
		fmt.eprintfln("Cannot create %q (%v).", output_path, open_err)
		return false
	}
	out := Output{file, true}
	encoded := stbi.write_png_to_func(write_chunk, &out, width, height, 4, raw_data(dst), width * 4)
	close_err := os.close(file)
	if encoded == 0 || !out.ok || close_err != nil {
		fmt.eprintfln("Failed to save %q.", output_path)
		return false
	}
	fmt.println("Saved", output_path)
	return true
}

print_help :: proc() {
	fmt.println(`Fill transparent PNG pixels and save a sibling file named <name>_filled.png.
The output uses 8-bit RGBA and replaces any existing file at that path.

Usage
  fill_png <image.png> [sor|idw]
  fill_png [--method sor|idw] <image.png>

Methods
  sor   Smooth full-resolution fill using four-neighbor SOR (default).
  idw   Fast inverse-distance fill using the first visible pixel in
        each cardinal direction. Pixels with no samples stay unchanged.

Options
  -m, -method, --method   Select the fill method.
  -h, -help, --help       Show this help. Running without arguments also works.

Examples
  fill_png "C:\Images\my sprite.png"
  fill_png sprite.png idw
  fill_png --method sor sprite.png`)
}

usage_error :: proc(message: string) {
	fmt.eprintln(message)
	fmt.eprintln("Run fill_png -h for usage.")
	os.exit(2)
}

cli_args :: proc() -> []string {
	when ODIN_OS == .Windows {
		// Read the wide command line to avoid losing characters to the ANSI code page.
		count: i32
		wide := win32.CommandLineToArgvW(win32.GetCommandLineW(), &count)
		if wide == nil { usage_error("Could not read command line.") }
		defer win32.LocalFree(wide)
		args := make([]string, count, context.temp_allocator)
		for arg, i in wide[:count] {
			args[i] = win32.wstring_to_utf8(arg, -1) or_else panic("Argument conversion failed")
		}
		return args[1:]
	} else {
		return os.args[1:]
	}
}

main :: proc() {
	args := cli_args()
	if len(args) == 0 {
		print_help()
		return
	}
	for arg in args {
		if arg == "-h" || arg == "-help" || arg == "--help" {
			print_help()
			return
		}
	}

	path: string
	method := Method.SOR
	method_set := false
	for i := 0; i < len(args); i += 1 {
		arg := args[i]
		name: string
		if arg == "--method" || arg == "-method" || arg == "-m" {
			i += 1
			if i == len(args) { usage_error("Expected sor or idw after the method option.") }
			name = args[i]
		} else if strings.has_prefix(arg, "--method=") || strings.has_prefix(arg, "-method=") {
			name = arg[strings.index_byte(arg, '=')+1:]
		} else if strings.has_prefix(arg, "-") {
			usage_error(fmt.tprintf("Unknown option %q.", arg))
		} else if path == "" {
			if arg == "" { usage_error("Expected a PNG path.") }
			path = arg
			continue
		} else {
			name = arg
		}
		if method_set { usage_error("Specify only one fill method.") }
		method_set = true
		if strings.equal_fold(name, "sor") {
			method = .SOR
		} else if strings.equal_fold(name, "idw") {
			method = .IDW
		} else {
			usage_error(fmt.tprintf("Unknown method %q. Choose sor or idw.", name))
		}
	}
	if path == "" { usage_error("Expected a PNG path.") }
	if !process_png(path, method) {
		os.exit(1)
	}
}

