import MetalKit

/// Draws the triangle stream produced by the C++ core. Holds no game state.
final class Renderer {
    private struct Uniforms { var viewProj: simd_float4x4; var mode: Int32 }
    private let queue: MTLCommandQueue
    private let pipeline: MTLRenderPipelineState
    private let depth: MTLDepthStencilState
    private var buffers: [MTLBuffer] = []
    private var index = 0
    private let inFlight = DispatchSemaphore(value: 3)
    private let capacity = 180_000
    private let stride = 9 * MemoryLayout<Float>.stride

    init(view: MTKView) {
        let device = view.device!
        queue = device.makeCommandQueue()!
        let library = device.makeDefaultLibrary()!
        let d = MTLRenderPipelineDescriptor()
        d.vertexFunction = library.makeFunction(name: "vs")
        d.fragmentFunction = library.makeFunction(name: "fs")
        d.colorAttachments[0].pixelFormat = view.colorPixelFormat
        d.depthAttachmentPixelFormat = view.depthStencilPixelFormat
        d.rasterSampleCount = view.sampleCount
        pipeline = try! device.makeRenderPipelineState(descriptor: d)
        let ds = MTLDepthStencilDescriptor()
        ds.depthCompareFunction = .lessEqual
        ds.isDepthWriteEnabled = true
        depth = device.makeDepthStencilState(descriptor: ds)!
        for _ in 0..<3 { buffers.append(device.makeBuffer(length: capacity * stride, options: .storageModeShared)!) }
    }

    func draw(in view: MTKView, frame: IRagFrame) {
        guard let pass = view.currentRenderPassDescriptor, let drawable = view.currentDrawable else { return }
        inFlight.wait()
        index = (index + 1) % buffers.count
        let buffer = buffers[index]
        let count = min(Int(frame.vertexCount), capacity)
        memcpy(buffer.contents(), frame.vertices, count * stride)

        let commands = queue.makeCommandBuffer()!
        let semaphore = inFlight
        commands.addCompletedHandler { _ in semaphore.signal() }
        let encoder = commands.makeRenderCommandEncoder(descriptor: pass)!
        encoder.setRenderPipelineState(pipeline)
        encoder.setDepthStencilState(depth)
        encoder.setVertexBuffer(buffer, offset: 0, index: 0)

        var matrix = frame.viewProj
        let viewProj = withUnsafeBytes(of: &matrix) { $0.load(as: simd_float4x4.self) }
        func draw(_ from: Int, _ to: Int, mode: Int32) {
            guard to > from else { return }
            var u = Uniforms(viewProj: viewProj, mode: mode)
            encoder.setVertexBytes(&u, length: MemoryLayout<Uniforms>.stride, index: 1)
            encoder.drawPrimitives(type: .triangle, vertexStart: from, vertexCount: to - from)
        }
        let viewStart = min(Int(frame.viewStart), count)
        draw(0, viewStart, mode: 0)
        draw(Int(frame.shadowStart), viewStart, mode: 1)   // planar contact shadow
        draw(viewStart, count, mode: 2)                    // view model, never clips walls
        encoder.endEncoding()
        commands.present(drawable)
        commands.commit()
    }
}
