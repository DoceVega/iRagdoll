import MetalKit
import UIKit

/// Touch zones: left half = floating movement stick, right half = look.
final class ControlsView: UIView {
    var onMove: (Float, Float) -> Void = { _, _ in }
    var onLook: (Float, Float) -> Void = { _, _ in }
    private var moveTouch: UITouch?
    private var lookTouch: UITouch?
    private var origin = CGPoint.zero
    private let base = CALayer(), knob = CALayer()

    override init(frame: CGRect) {
        super.init(frame: frame)
        isMultipleTouchEnabled = true
        for (l, r, a) in [(base, CGFloat(50), 0.12), (knob, CGFloat(22), 0.35)] {
            l.bounds = CGRect(x: 0, y: 0, width: r * 2, height: r * 2)
            l.cornerRadius = r
            l.backgroundColor = UIColor.white.withAlphaComponent(a).cgColor
            l.isHidden = true
            layer.addSublayer(l)
        }
    }
    required init?(coder: NSCoder) { fatalError() }

    override func touchesBegan(_ touches: Set<UITouch>, with event: UIEvent?) {
        for t in touches {
            let p = t.location(in: self)
            if p.x < bounds.midX, moveTouch == nil {
                moveTouch = t
                origin = p
                place(base, p); place(knob, p)
                base.isHidden = false; knob.isHidden = false
            } else if lookTouch == nil {
                lookTouch = t
            }
        }
    }

    override func touchesMoved(_ touches: Set<UITouch>, with event: UIEvent?) {
        for t in touches {
            let p = t.location(in: self)
            if t == moveTouch {
                var dx = p.x - origin.x, dy = p.y - origin.y
                let l = max(hypot(dx, dy), 1), m = min(l, 50)
                dx *= m / l; dy *= m / l
                place(knob, CGPoint(x: origin.x + dx, y: origin.y + dy))
                onMove(Float(dx / 50), Float(-dy / 50))
            } else if t == lookTouch {
                let q = t.previousLocation(in: self)
                onLook(Float(p.x - q.x) * 0.006, Float(q.y - p.y) * 0.006)
            }
        }
    }

    override func touchesEnded(_ touches: Set<UITouch>, with event: UIEvent?) { end(touches) }
    override func touchesCancelled(_ touches: Set<UITouch>, with event: UIEvent?) { end(touches) }

    private func end(_ touches: Set<UITouch>) {
        for t in touches {
            if t == moveTouch {
                moveTouch = nil
                base.isHidden = true; knob.isHidden = true
                onMove(0, 0)
            }
            if t == lookTouch { lookTouch = nil }
        }
    }

    private func place(_ l: CALayer, _ p: CGPoint) {
        CATransaction.begin()
        CATransaction.setDisableActions(true)
        l.position = p
        CATransaction.commit()
    }
}

final class GameViewController: UIViewController, MTKViewDelegate {
    private let sim = irag_create()!
    private var renderer: Renderer!
    private var metalView: MTKView!
    private var lastTime: CFTimeInterval = 0
    private var frames = 0
    private var fps = 0.0, fpsStart: CFTimeInterval = 0
    private let hud = UILabel()
    private var slots: [UIButton] = []
    private var grabButton: UIButton!
    private var motorButton: UIButton!

    override var prefersStatusBarHidden: Bool { true }
    override var prefersHomeIndicatorAutoHidden: Bool { true }
    override var preferredScreenEdgesDeferringSystemGestures: UIRectEdge { .all }
    override var supportedInterfaceOrientations: UIInterfaceOrientationMask { .landscape }

    deinit { irag_destroy(sim) }

    override func loadView() {
        metalView = MTKView(frame: UIScreen.main.bounds, device: MTLCreateSystemDefaultDevice())
        metalView.depthStencilPixelFormat = .depth32Float
        metalView.sampleCount = 4
        metalView.preferredFramesPerSecond = 60
        metalView.isMultipleTouchEnabled = true
        view = metalView
    }

    override func viewDidLoad() {
        super.viewDidLoad()
        renderer = Renderer(view: metalView)
        metalView.delegate = self
        buildControls()
    }

    private func button(_ title: String, size: CGSize, action: @escaping () -> Void) -> UIButton {
        let b = UIButton(type: .custom, primaryAction: nil)
        b.setTitle(title, for: .normal)
        b.titleLabel?.font = .systemFont(ofSize: 13, weight: .semibold)
        b.backgroundColor = UIColor(white: 0, alpha: 0.35)
        b.layer.cornerRadius = min(size.width, size.height) / 2
        b.addAction(UIAction { _ in action() }, for: .touchDown)
        b.translatesAutoresizingMaskIntoConstraints = false
        view.addSubview(b)
        b.widthAnchor.constraint(equalToConstant: size.width).isActive = true
        b.heightAnchor.constraint(equalToConstant: size.height).isActive = true
        return b
    }

    private func buildControls() {
        let controls = ControlsView(frame: view.bounds)
        controls.autoresizingMask = [.flexibleWidth, .flexibleHeight]
        controls.onMove = { [unowned self] x, y in irag_move(sim, x, y) }
        controls.onLook = { [unowned self] x, y in irag_look(sim, x, y) }
        view.addSubview(controls)

        let g = view.safeAreaLayoutGuide
        let cross = UILabel()
        cross.text = "+"
        cross.font = .systemFont(ofSize: 22, weight: .light)
        cross.textColor = .white
        hud.font = .monospacedSystemFont(ofSize: 11, weight: .regular)
        hud.textColor = .white
        hud.numberOfLines = 0
        for l in [cross, hud] {
            l.translatesAutoresizingMaskIntoConstraints = false
            view.addSubview(l)
        }

        let use = button("USE", size: CGSize(width: 76, height: 76)) { [unowned self] in irag_use(sim) }
        grabButton = button("GRAB", size: CGSize(width: 60, height: 60)) { [unowned self] in irag_grab(sim) }
        let reset = button("RESET", size: CGSize(width: 62, height: 32)) { [unowned self] in irag_reset(sim) }
        motorButton = button("MOTOR ON", size: CGSize(width: 90, height: 32)) { [unowned self] in irag_toggle_motor(sim) }
        let layers = button("LAYERS", size: CGSize(width: 70, height: 32)) { [unowned self] in irag_cycle_view(sim) }
        for (i, name) in ["GUN", "BALL", "FRAG"].enumerated() {
            slots.append(button(name, size: CGSize(width: 56, height: 36)) { [unowned self] in irag_select(sim, Int32(i)) })
        }
        let bar = UIStackView(arrangedSubviews: slots)
        bar.spacing = 8
        bar.translatesAutoresizingMaskIntoConstraints = false
        view.addSubview(bar)

        NSLayoutConstraint.activate([
            cross.centerXAnchor.constraint(equalTo: view.centerXAnchor),
            cross.centerYAnchor.constraint(equalTo: view.centerYAnchor),
            hud.leadingAnchor.constraint(equalTo: g.leadingAnchor, constant: 10),
            hud.topAnchor.constraint(equalTo: g.topAnchor, constant: 8),
            use.trailingAnchor.constraint(equalTo: g.trailingAnchor, constant: -22),
            use.bottomAnchor.constraint(equalTo: g.bottomAnchor, constant: -24),
            grabButton.trailingAnchor.constraint(equalTo: use.leadingAnchor, constant: -16),
            grabButton.bottomAnchor.constraint(equalTo: use.centerYAnchor, constant: 8),
            bar.centerXAnchor.constraint(equalTo: view.centerXAnchor),
            bar.bottomAnchor.constraint(equalTo: g.bottomAnchor, constant: -10),
            reset.trailingAnchor.constraint(equalTo: g.trailingAnchor, constant: -10),
            reset.topAnchor.constraint(equalTo: g.topAnchor, constant: 8),
            motorButton.trailingAnchor.constraint(equalTo: reset.leadingAnchor, constant: -8),
            motorButton.topAnchor.constraint(equalTo: reset.topAnchor),
            layers.trailingAnchor.constraint(equalTo: motorButton.leadingAnchor, constant: -8),
            layers.topAnchor.constraint(equalTo: reset.topAnchor),
        ])
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func draw(in view: MTKView) {
        let now = CACurrentMediaTime()
        let dt = lastTime == 0 ? 1.0 / 60 : now - lastTime
        lastTime = now
        irag_advance(sim, Float(dt))
        let size = view.drawableSize
        renderer.draw(in: view, frame: irag_frame(sim, Float(size.width / max(size.height, 1))))

        frames += 1
        if now - fpsStart >= 0.5 {
            fps = Double(frames) / (now - fpsStart)
            frames = 0
            fpsStart = now
            let thermal: String
            switch ProcessInfo.processInfo.thermalState {
            case .nominal: thermal = "nominal"
            case .fair: thermal = "fair"
            case .serious: thermal = "serious"
            case .critical: thermal = "critical"
            @unknown default: thermal = "?"
            }
            hud.text = String(format: "%.0f fps | heat %@ | ", fps, thermal) + String(cString: irag_hud(sim))
            motorButton.setTitle(irag_motor_on(sim) != 0 ? "MOTOR ON" : "MOTOR OFF", for: .normal)
            let current = Int(irag_slot(sim))
            for (i, b) in slots.enumerated() {
                b.backgroundColor = i == current ? UIColor(white: 1, alpha: 0.35) : UIColor(white: 0, alpha: 0.35)
            }
            grabButton.setTitle(irag_holding(sim) != 0 ? "DROP IT" : "GRAB", for: .normal)
        }
    }
}
