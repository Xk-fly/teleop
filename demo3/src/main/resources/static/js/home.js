// home.js
// 功能：
// 1. GPR 探地雷达数据处理与三维可视化
// 2. ROS 机器人运动控制 (WebSocket + Stomp + 长按连续发送)
// 3. 多面板切换 (GPR / Robot)

(function () {
    // ==========================================
    // 0. 全局配置与状态
    // ==========================================

    // GPR 相关
    let showAnnotation = false;      // 标注开关状态
    let annotation3DGroups = [];     // 存储 3D 标注对象
    let gprResult = null;            // 缓存 GPR 结果

    // ROS 机器人相关
    let stompClient = null;          // WebSocket 客户端
    let motionTimer = null;          // ✅ 运动控制定时器 (用于实现长按连续移动)

    // ⚙️ 机器人运动参数配置
    const SPEEDS = {
        LINEAR: 0.5,   // 前进/后退线速度 (m/s)
        ANGULAR: 1.0,   // 转向角速度 (rad/s)
        STRAFE: 0.3    // ✅ 新增：横向移动速度 (m/s) (螃蟹步通常慢一点)
    };

    // GPR 算法配置
    const CONFIG = {
        brightnessThreshold: 200,
        minRadius: 3,
        radiusPadding: 6
    };

    // 管道连接配置
    const LINK_CONFIG = {
        maxZDiff: 0.1,
        maxYDiff: 0.1
    };

    // ==========================================
    // 1. 辅助算法与工具函数
    // ==========================================

    function $(id) { return document.getElementById(id); }

    function setStatus(text, type) {
        const statusSpan = $("gprStatus");
        if (!statusSpan) return;
        statusSpan.textContent = text || "";
        statusSpan.classList.remove("error", "success");
        if (type) statusSpan.classList.add(type);
    }

    // 连通域检测算法 (GPR)
    function detectBlobs(matrix) {
        if (!matrix || !matrix.length) return [];
        const rows = matrix.length;
        const cols = matrix[0].length;
        const visited = new Uint8Array(rows * cols);
        const blobs = [];

        let min = Infinity, max = -Infinity;
        for (let r = 0; r < rows; r++) {
            for (let c = 0; c < cols; c++) {
                const v = matrix[r][c];
                if (v < min) min = v;
                if (v > max) max = v;
            }
        }

        const range = max - min + 1e-9;
        const realThreshold = min + (CONFIG.brightnessThreshold / 255.0) * range;

        for (let r = 0; r < rows; r++) {
            for (let c = 0; c < cols; c++) {
                const idx = r * cols + c;
                if (visited[idx]) continue;
                if (matrix[r][c] > realThreshold) {
                    const blob = floodFill(matrix, r, c, rows, cols, visited, realThreshold);
                    if (blob.radius > CONFIG.minRadius) {
                        blobs.push(blob);
                    }
                }
            }
        }
        return blobs;
    }

    function floodFill(matrix, startR, startC, rows, cols, visited, threshold) {
        const queue = [{ r: startR, c: startC }];
        visited[startR * cols + startC] = 1;
        let minR = startR, maxR = startR;
        let minC = startC, maxC = startC;
        while (queue.length > 0) {
            const curr = queue.shift();
            if (curr.r < minR) minR = curr.r;
            if (curr.r > maxR) maxR = curr.r;
            if (curr.c < minC) minC = curr.c;
            if (curr.c > maxC) maxC = curr.c;
            const neighbors = [
                { r: curr.r - 1, c: curr.c }, { r: curr.r + 1, c: curr.c },
                { r: curr.r, c: curr.c - 1 }, { r: curr.r, c: curr.c + 1 }
            ];
            for (let n of neighbors) {
                if (n.r >= 0 && n.r < rows && n.c >= 0 && n.c < cols) {
                    const nIdx = n.r * cols + n.c;
                    if (!visited[nIdx] && matrix[n.r][n.c] > threshold) {
                        visited[nIdx] = 1;
                        queue.push(n);
                    }
                }
            }
        }
        const centerR = (minR + maxR) / 2;
        const centerC = (minC + maxC) / 2;
        const radius = Math.max((maxR - minR), (maxC - minC)) / 2;
        return { row: centerR, col: centerC, radius: radius };
    }

    // ==========================================
    // 2. 页面初始化逻辑 (DOMContentLoaded)
    // ==========================================

    document.addEventListener("DOMContentLoaded", function () {
        // --- A. 获取 DOM ---
        const btn3D = $("btn3DReconstruct");
        const btnRobotNav = $("btnRobotNav");
        const btnPathFault = $("btnPathFault");

        const gprPanel = $("gprPanel");
        const robotPanel = $("robotNavPanel");

        const btnStart = $("btnStartGpr");
        const segmentSelect = $("segmentSelect");
        const btnAnno = $("btnToggleAnnotation");

        // --- B. 初始化 WebSocket 连接 ---
        connectWebSocket();

        // --- C. 面板切换逻辑 ---
        function switchMainPanel(target) {
            console.log("切换面板模式至:", target);
            // 隐藏所有
            if (gprPanel) { gprPanel.classList.add("hidden"); gprPanel.style.display = 'none'; }
            if (robotPanel) { robotPanel.classList.add("hidden"); robotPanel.style.display = 'none'; }

            // 显示目标
            if (target === 'gpr' && gprPanel) {
                gprPanel.classList.remove("hidden");
                gprPanel.style.display = 'flex';
                scrollToMain();
            } else if (target === 'robot' && robotPanel) {
                robotPanel.classList.remove("hidden");
                robotPanel.style.display = 'flex';
                scrollToMain();
            }
        }

        function scrollToMain() {
            const mainArea = $("mainArea");
            if (mainArea) mainArea.scrollIntoView({ behavior: "smooth", block: "start" });
        }

        // --- D. 绑定底部导航按钮 ---
        if (btn3D) btn3D.addEventListener("click", () => switchMainPanel('gpr'));
        if (btnRobotNav) btnRobotNav.addEventListener("click", () => switchMainPanel('robot'));
        if (btnPathFault) btnPathFault.addEventListener("click", () => {
            switchMainPanel('none');
            alert("功能开发中...");
        });

        // --- E. 绑定 GPR 按钮 ---
        if (btnStart) btnStart.addEventListener("click", startGprProcessing);

        if (btnAnno) {
            btnAnno.addEventListener("click", function () {
                showAnnotation = !showAnnotation;
                this.textContent = "显示标注: " + (showAnnotation ? "ON" : "OFF");
                this.classList.toggle("active", showAnnotation);
                if (segmentSelect && !segmentSelect.disabled) {
                    const idx = parseInt(segmentSelect.value, 10);
                    if (!isNaN(idx)) showSegment(idx);
                }
                annotation3DGroups.forEach(g => g.visible = showAnnotation);
            });
        }
        if (segmentSelect) segmentSelect.disabled = true;

        // --- F. 绑定机器人运动控制按钮 (长按连续发送) ---
        const motionBtnIds = ['btnMoveForward', 'btnMoveBackward',
            'btnTurnLeft', 'btnTurnRight',
            'btnStopMove',
            'btnStrafeLeft', 'btnStrafeRight'];

        motionBtnIds.forEach(id => {
            const btn = $(id);
            if (btn) {
                // 鼠标/手指按下 -> 开始 (启动定时器)
                btn.addEventListener('mousedown', () => handleMotion(id, 'start'));
                btn.addEventListener('touchstart', (e) => { e.preventDefault(); handleMotion(id, 'start'); }, { passive: false });

                // 鼠标/手指松开或移出 -> 停止 (清除定时器)
                btn.addEventListener('mouseup', () => handleMotion(id, 'stop'));
                btn.addEventListener('mouseleave', () => handleMotion(id, 'stop'));
                btn.addEventListener('touchend', (e) => { e.preventDefault(); handleMotion(id, 'stop'); });
            }
        });
    });

    // ==========================================
    // 3. WebSocket 与 机器人控制函数
    // ==========================================

    function connectWebSocket() {
        console.log("正在尝试建立 WebSocket 连接...");
        if (typeof SockJS === 'undefined' || typeof Stomp === 'undefined') {
            console.error("缺少 SockJS 或 Stomp 库，无法连接机器人！");
            setStatus("依赖库丢失", "error");
            return;
        }

        const socket = new SockJS('/ws'); // Spring Boot 端点
        stompClient = Stomp.over(socket);
        stompClient.debug = null; // 关闭调试刷屏

        stompClient.connect({}, function (frame) {
            console.log('%c✅ WebSocket 连接成功！', 'color: green; font-weight: bold;');
            setStatus("机器人已连接", "success");
        }, function (error) {
            console.error('WebSocket 连接失败:', error);
            setStatus("机器人未连接", "error");
        });
    }

    // 优化后的运动处理函数
    function handleMotion(btnId, action) {
        // --- 停止逻辑 (最高优先级) ---
        if (action === 'stop' || btnId === 'btnStopMove') {
            // 1. 立即清除定时器 (切断后续供弹)
            if (motionTimer) {
                clearInterval(motionTimer);
                motionTimer = null;
            }
            // 2. 立即发送停止指令 (发送 2 次以防丢包，这是工业级常用 trick)
            // ✅ 修复点1：补全参数 (0.0, 0.0, 0.0, false)
            sendMoveCommand(0.0, 0.0, 0.0, false); // 第一发
            setTimeout(() => sendMoveCommand(0.0, 0.0, 0.0, true), 20); // 20ms后再补一发，确保停住
            return;
        }

        // --- 开始逻辑 ---

        // 1. 如果已经有定时器在跑（说明在长按中），不要重复触发
        if (motionTimer) return;

        // 2. 确定速度
        let v = 0.0; // 线速度 x (前后)
        let w = 0.0; // 角速度 z (旋转)
        let y = 0.0; // 线速度 y (横移)
        switch (btnId) {
            case 'btnMoveForward':  v = SPEEDS.LINEAR; break;
            case 'btnMoveBackward': v = -SPEEDS.LINEAR; break;
            case 'btnTurnLeft':     w = SPEEDS.ANGULAR; break;
            case 'btnTurnRight':    w = -SPEEDS.ANGULAR; break;
            case 'btnStrafeLeft':   y = SPEEDS.STRAFE; break;
            case 'btnStrafeRight':  y = -SPEEDS.STRAFE; break;
        }

        // ✅ 修复点2：判断条件加入 || y !== 0，否则点击横移没反应
        if (v !== 0 || w !== 0 || y !== 0) {
            // 3. 【关键】在开启定时器前，立即发送第一帧！减少起步延迟
            // ✅ 修复点3：调用时传入 y
            sendMoveCommand(v, w, y, true);

            // 4. 开启心跳包 (建议改为 100ms - 200ms，太快会阻塞网络)
            motionTimer = setInterval(() => {
                // ✅ 修复点4：定时器里也要传入 y
                sendMoveCommand(v, w, y, false);
            }, 150); // 改为 150ms，减轻后端压力
        }
    }

    // ✅ 修改后的 sendMoveCommand：增加日志开关
    function sendMoveCommand(v, w, y, showLog = true) {
        if (stompClient && stompClient.connected) {
            // 构建 payload，加入 y
            const payload = JSON.stringify({
                'v': v,
                'w': w,
                'y': y || 0.0 // ✅ 防御性编程：防止y是undefined
            });
            stompClient.send("/app/move", {}, payload);

            // 只有需要时才打印日志，防止 setInterval 刷屏
            if (showLog) {
                console.log(`🚀 发送指令: v=${v}, w=${w}, y=${y}`);
            }
        } else {
            if (showLog) console.warn("⚠️ WebSocket 未连接，无法发送指令");
        }
    }

    // 调用后端接口
    function startGprProcessing() {
        const input = $("folderPathInput");
        if (!input) return;

        const folderPath = input.value.trim();
        if (!folderPath) {
            alert("请先输入服务器上的数据文件夹路径！");
            return;
        }

        setStatus("正在处理，请稍候……", null);

        fetch("/api/gpr/process?folderPath=" + encodeURIComponent(folderPath), {
            method: "POST",
            headers: {
                "Content-Type": "application/json"
            },
            body: JSON.stringify({})   // 如需自定义参数，可在这里传 GprConfig
        })
            .then(function (res) {
                if (!res.ok) {
                    throw new Error("后端返回错误状态：" + res.status);
                }
                return res.json();
            })
            .then(function (data) {
                if (!data || !data.segments || !data.segments.length) {
                    throw new Error("返回数据为空或格式不正确");
                }
                setStatus("处理完成。当前显示的是第 1 段 B 扫结果。", "success");
                renderGprResults(data);
            })
            .catch(function (err) {
                console.error(err);
                setStatus("处理失败：" + err.message, "error");
            });
    }

    // 渲染一次完整结果：填充下拉框 + 默认显示第 1 段 + 画 Z 字 3D
    function renderGprResults(result) {
        if (!result || !result.segments || !result.segments.length) {
            throw new Error("返回数据中没有 segments");
        }
        gprResult = result;

        // ✅ 数据加载成功后，显示标注按钮
        const btnAnno = $("btnToggleAnnotation");
        if (btnAnno) btnAnno.style.display = "inline-block";

        const segmentSelect = $("segmentSelect");
        if (segmentSelect) {
            segmentSelect.innerHTML = "";
            result.segments.forEach(function (seg, idx) {
                const opt = document.createElement("option");
                opt.value = String(idx);
                const vStr = seg.vBest != null ? (" v*=" + seg.vBest.toFixed(4) + " m/ns") : "";
                const name = seg.fileName || ("剖面" + (idx + 1));
                opt.textContent = (idx + 1) + " - " + name + vStr;
                segmentSelect.appendChild(opt);
            });
            segmentSelect.disabled = false;
            segmentSelect.onchange = function () {
                const index = parseInt(segmentSelect.value, 10);
                if (!isNaN(index)) showSegment(index);
            };
            segmentSelect.value = "0";
        }

        showSegment(0);
        render3DZigzagAll(result, true);
    }

    // 显示指定索引的剖面（2D）
    function showSegment(index) {
        if (!gprResult || !gprResult.segments) return;
        if (index < 0 || index >= gprResult.segments.length) return;

        const seg = gprResult.segments[index];

        if (seg.rawData) {
            render2DCanvas("raw2dCanvas", seg.rawData);
        }
        if (seg.migratedData) {
            render2DCanvas("mig2dCanvas", seg.migratedData);
        }

        setStatus("处理完成。当前显示的是第 " + (index + 1) + " 段 B 扫结果。", "success");
    }

    // ====================== 2D 灰度图绘制 ======================

    function render2DCanvas(canvasId, matrix) {
        const canvas = $(canvasId);
        if (!canvas || !matrix || !matrix.length || !matrix[0].length) return;

        const rows = matrix.length;
        const cols = matrix[0].length;
        const maxCanvasWidth = 500;
        const maxCanvasHeight = 500;

        let scaleX = 1, scaleY = 1;
        if (cols > maxCanvasWidth) scaleX = cols / maxCanvasWidth;
        if (rows > maxCanvasHeight) scaleY = rows / maxCanvasHeight;

        const stepX = Math.ceil(scaleX);
        const stepY = Math.ceil(scaleY);
        const w = Math.ceil(cols / stepX);
        const h = Math.ceil(rows / stepY);

        canvas.width = w;
        canvas.height = h;

        const ctx = canvas.getContext("2d");
        const imgData = ctx.createImageData(w, h);

        let min = Infinity, max = -Infinity;
        for (let r = 0; r < rows; r += stepY) {
            for (let c = 0; c < cols; c += stepX) {
                const v = matrix[r][c];
                if (v < min) min = v;
                if (v > max) max = v;
            }
        }
        if (max === min) max = min + 1e-9;

        let idx = 0;
        for (let y = 0, r = 0; r < rows; r += stepY, y++) {
            for (let x = 0, c = 0; c < cols; c += stepX, x++) {
                const v = matrix[r][c];
                let norm = (v - min) / (max - min);
                norm = Math.pow(norm, 0.7);
                const gray = Math.max(0, Math.min(255, Math.round(norm * 255)));
                imgData.data[idx++] = gray;
                imgData.data[idx++] = gray;
                imgData.data[idx++] = gray;
                imgData.data[idx++] = 255;
            }
        }
        ctx.putImageData(imgData, 0, 0);

        // ✅ 绘制标注红圈 (仅针对偏移后剖面 mig2dCanvas)
        if (canvasId === "mig2dCanvas" && showAnnotation) {
            const blobs = detectBlobs(matrix);

            ctx.lineWidth = 1;
            ctx.strokeStyle = "#ff0000"; // 红色
            ctx.shadowColor = "red";
            ctx.shadowBlur = 5;

            blobs.forEach(blob => {
                ctx.beginPath();
                const cx = blob.col / stepX;
                const cy = blob.row / stepY;
                const r = (blob.radius + CONFIG.radiusPadding) / Math.max(stepX, stepY);

                ctx.arc(cx, cy, r, 0, 2 * Math.PI);
                ctx.stroke();
            });
        }
    }

    // ====================== Z 字型三维拼接 ======================

    // 渲染所有剖面，按 Z 字路径拼接到一个三维坐标系（带交互 + 轴）
    function render3DZigzagAll(result, useMigrated) {
        const container = $("threeContainer");
        if (!container) return;

        if (typeof THREE === "undefined") {
            setStatus("three.js 未成功加载，无法显示三维视图。", "error");
            console.error("THREE is not defined. 检查 three.min.js 是否正确引入。");
            return;
        }

        const segments = result.segments || [];
        if (!segments.length) return;

        // 清空旧内容
        container.innerHTML = "";
        annotation3DGroups = []; // ✅ 清空旧的标注组

        // 记录每个剖面的标注圆心和半径，用于后续用圆柱连接
        const segmentAnnoCenters = [];
        const allCenters = [];
        let globalCenterId = 0;

        // 1. 统计所有剖面的幅值范围（统一色标）
        let vMin = Infinity;
        let vMax = -Infinity;
        segments.forEach(seg => {
            const mat = useMigrated ? seg.migratedData : seg.rawData;
            if (!mat) return;
            const rows = mat.length;
            const cols = mat[0].length;
            for (let r = 0; r < rows; r++) {
                for (let c = 0; c < cols; c++) {
                    const v = mat[r][c];
                    if (v < vMin) vMin = v;
                    if (v > vMax) vMax = v;
                }
            }
        });
        if (vMax === vMin) vMax = vMin + 1e-9;

        // 2. three.js 基本场景（不使用任何灯光）
        let width = container.clientWidth;
        let height = container.clientHeight;
        if (!width || !height) {
            width = 800;
            height = 500;
            container.style.minWidth = "800px";
            container.style.minHeight = "500px";
        }

        const scene = new THREE.Scene();
        scene.background = new THREE.Color(0xffffff);

        const camera = new THREE.PerspectiveCamera(45, width / height, 0.1, 10000);

        const renderer = new THREE.WebGLRenderer({ antialias: true });
        renderer.setSize(width, height);
        renderer.toneMapping = THREE.NoToneMapping;
        container.appendChild(renderer.domElement);

        // 所有剖面和路径统一放在 world 组里
        const world = new THREE.Group();
        scene.add(world);

        // 3. 计算几何包围盒 + 最大深度（单位：m）
        const bounds = {
            minX: Infinity, maxX: -Infinity,
            minY: Infinity, maxY: -Infinity,
            minZ: Infinity, maxZ: -Infinity
        };
        let maxDepth = 0.0;  // 真实深度（正值，单位 m）

        // 3.1 逐段构建 Z 字平面
        segments.forEach((seg, segIndex) => {
            const mat = useMigrated ? seg.migratedData : seg.rawData;
            const geo = seg.geometry;
            if (!mat || !geo) return;

            // 记录该段最大深度
            if (geo.zAxis && geo.zAxis.length > 0) {
                const d = geo.zAxis[geo.zAxis.length - 1]; // 单位 m
                if (d > maxDepth) maxDepth = d;
            }

            const mesh = buildSegmentMesh(mat, geo, vMin, vMax, bounds);
            world.add(mesh);

            // ✅ 3D 标注圆环 + 记录圆心和半径
            if (useMigrated && seg.migratedData) {
                const blobs = detectBlobs(seg.migratedData);
                const annoGroup = new THREE.Group();

                const phi = geo.phiRad || 0.0;
                const startX = geo.startX || 0.0;
                const startY = geo.startY || 0.0;
                const cosPhi = Math.cos(phi);
                const sinPhi = Math.sin(phi);

                const rows = seg.migratedData.length;
                const cols = seg.migratedData[0].length;

                // 1. 获取或计算坐标轴数据
                const zAxis = (geo.zAxis && geo.zAxis.length === rows)
                    ? geo.zAxis
                    : Array.from({ length: rows }, (_, i) => i * 0.02);

                const uAxis = (geo.uAxis && geo.uAxis.length === cols)
                    ? geo.uAxis
                    : Array.from({ length: cols }, (_, i) => i * 0.02);

                // 2. 计算比例尺 (关键步骤：计算 1 个像素代表多少米)
                const widthInMeters = uAxis[cols - 1] - uAxis[0];
                const scaleX = widthInMeters / cols;

                const heightInMeters = zAxis[rows - 1] - zAxis[0];
                const scaleY = heightInMeters / rows;

                const metersPerPixel = (scaleX + scaleY) / 2 || 0.02;

                // 当前剖面的标注列表
                const centersThisSeg = [];

                blobs.forEach(blob => {
                    // --- A. 位置计算 ---
                    const rIdx = Math.min(Math.max(0, Math.round(blob.row)), rows - 1);
                    const depth = zAxis[rIdx];   // z 轴上的物理坐标 (m, down)

                    const cIdx = Math.min(Math.max(0, Math.round(blob.col)), cols - 1);
                    const uVal = uAxis[cIdx];

                    const worldX = startX + uVal * cosPhi;
                    const worldZ = startY + uVal * sinPhi; // 注意：这里在 addAxes 里被解释为 y(m)
                    const worldY = -depth;                 // 深度向下为负（worldY）

                    // --- B. 半径动态计算 ---
                    const pixelRadius = blob.radius + CONFIG.radiusPadding;
                    const ringRadius = (pixelRadius * metersPerPixel) * 0.6;
                    const tubeThickness = 0.01;

                    const geometry = new THREE.TorusGeometry(ringRadius, tubeThickness, 16, 32);
                    const material = new THREE.MeshBasicMaterial({ color: 0xff0000 });
                    const ring = new THREE.Mesh(geometry, material);

                    // --- C. 姿态与定位 ---
                    ring.position.set(worldX, worldY, worldZ);
                    ring.rotation.y = -phi;

                    annoGroup.add(ring);

                    // 记录圆心和半径 + 在坐标轴上的投影
                    const centerObj = {
                        id: globalCenterId++,
                        center: new THREE.Vector3(worldX, worldY, worldZ),
                        radius: ringRadius,
                        zCoord: depth,   // 对应 z 轴的坐标值 (m, down)
                        yCoord: worldZ,  // 对应 y 轴的坐标值 (m)
                        segIndex: segIndex
                    };
                    centersThisSeg.push(centerObj);
                    allCenters[centerObj.id] = centerObj;
                });

                annoGroup.visible = showAnnotation;
                world.add(annoGroup);
                annotation3DGroups.push(annoGroup);

                // 保存当前剖面的标注中心
                segmentAnnoCenters.push(centersThisSeg);
            }
        });

        // ================= 3.2 剖面之间的圆柱连接（按管道分组、不同颜色） =================
        if (segmentAnnoCenters.length >= 2) {
            const edges = [];

            // 1) 构建“相邻剖面”的连接边
            for (let i = 0; i < segmentAnnoCenters.length - 1; i++) {
                const listA = segmentAnnoCenters[i];
                const listB = segmentAnnoCenters[i + 1];

                listA.forEach(a => {
                    listB.forEach(b => {
                        // “同一水平面”：z 轴投影差得小
                        const zDiff = Math.abs(a.zCoord - b.zCoord);
                        // “同一垂直面”：y 轴投影差得小
                        const yDiff = Math.abs(a.yCoord - b.yCoord);

                        if (zDiff <= LINK_CONFIG.maxZDiff &&
                            yDiff <= LINK_CONFIG.maxYDiff) {

                            const radius = (a.radius + b.radius) / 2;
                            const cylinder = createHollowCylinderBetween(
                                a.center,
                                b.center,
                                radius
                            );
                            if (cylinder) {
                                edges.push({
                                    aId: a.id,
                                    bId: b.id,
                                    mesh: cylinder
                                });
                            }
                        }
                    });
                });
            }

            // 2) 用并查集根据 edges 做“管道分组”（连通分量）
            if (edges.length > 0 && allCenters.length > 0) {
                const parent = new Array(allCenters.length);
                for (let i = 0; i < allCenters.length; i++) parent[i] = i;

                function find(x) {
                    if (parent[x] !== x) parent[x] = find(parent[x]);
                    return parent[x];
                }

                function union(x, y) {
                    const fx = find(x);
                    const fy = find(y);
                    if (fx !== fy) parent[fy] = fx;
                }

                edges.forEach(e => union(e.aId, e.bId));

                // 按根节点把边分组 -> 每组是一条管道
                const pipelinesMap = new Map(); // root -> [meshes]
                edges.forEach(e => {
                    const root = find(e.aId);
                    let arr = pipelinesMap.get(root);
                    if (!arr) {
                        arr = [];
                        pipelinesMap.set(root, arr);
                    }
                    arr.push(e.mesh);
                });

                // 3) 给每条管道分配不同颜色，并单独建组
                const connPipelinesGroup = new THREE.Group();
                let pipelineIndex = 0;
                const pipelineCount = pipelinesMap.size;

                pipelinesMap.forEach(meshes => {
                    const pipelineGroup = new THREE.Group();

                    // 使用 HSL 均匀取色，颜色区分度比较高
                    const color = new THREE.Color().setHSL(
                        pipelineCount > 0 ? (pipelineIndex / pipelineCount) : 0,
                        0.8,
                        0.5
                    );
                    pipelineIndex++;

                    meshes.forEach(mesh => {
                        if (mesh.material && mesh.material.color) {
                            mesh.material.color.copy(color);
                        }
                        pipelineGroup.add(mesh);
                    });

                    connPipelinesGroup.add(pipelineGroup);
                });

                connPipelinesGroup.visible = showAnnotation;
                world.add(connPipelinesGroup);
                annotation3DGroups.push(connPipelinesGroup);
            }
        }

        // 3.3 路径折线（放在底部）
        if (Array.isArray(result.pathX) && Array.isArray(result.pathY) &&
            result.pathX.length === result.pathY.length) {

            const n = result.pathX.length;
            const points = [];
            for (let i = 0; i < n; i++) {
                const x = result.pathX[i];  // x 方向（m）
                const z = result.pathY[i];  // 横向（m）
                const y = -maxDepth;        // 底部（最大深度处）
                points.push(new THREE.Vector3(x, y, z));
            }
            const pathGeom = new THREE.BufferGeometry().setFromPoints(points);
            const pathMat = new THREE.LineBasicMaterial({ color: 0x000000 });
            world.add(new THREE.Line(pathGeom, pathMat));
        }

        // 3.4 画三维坐标轴（x(m), y(m), z(m,down)）
        if (maxDepth > 0) {
            addAxes(scene, bounds, maxDepth);
        }

        // 4. 相机围绕“数据中心”绕圈观察
        const centerX = (bounds.minX + bounds.maxX) / 2;
        const centerY = (bounds.minY + bounds.maxY) / 2;
        const centerZ = (bounds.minZ + bounds.maxZ) / 2;
        const center = new THREE.Vector3(centerX, centerY, centerZ);

        const spanX = bounds.maxX - bounds.minX;
        const spanZ = bounds.maxZ - bounds.minZ;
        const spanY = bounds.maxY - bounds.minY;
        const span = Math.max(spanX, spanZ, spanY) || 1.0;

        let radius = span * 2.0;
        let theta = Math.PI / 4; // 绕 Y 轴
        let phi = Math.PI / 4;   // 仰角

        function updateCamera() {
            const x = center.x + radius * Math.cos(phi) * Math.cos(theta);
            const y = center.y + radius * Math.sin(phi);
            const z = center.z + radius * Math.cos(phi) * Math.sin(theta);
            camera.position.set(x, y, z);
            camera.lookAt(center);
        }
        updateCamera();

        // ========== 交互：左键旋转，中键平移，滚轮缩放 ==========

        const dom = renderer.domElement;
        let isRotating = false;
        let isPanning = false;
        let lastX = 0;
        let lastY = 0;

        dom.addEventListener("mousedown", e => {
            if (e.button === 0) {           // 左键旋转
                isRotating = true;
                isPanning = false;
            } else if (e.button === 1) {    // 中键平移
                isPanning = true;
                isRotating = false;
            } else {
                return;
            }
            lastX = e.clientX;
            lastY = e.clientY;
        });

        window.addEventListener("mouseup", () => {
            isRotating = false;
            isPanning = false;
        });

        dom.addEventListener("contextmenu", e => e.preventDefault());

        dom.addEventListener("mousemove", e => {
            const dx = e.clientX - lastX;
            const dy = e.clientY - lastY;

            if (isRotating) {
                theta += dx * 0.005;
                phi += dy * 0.005;
                const eps = 0.1;
                phi = Math.max(eps, Math.min(Math.PI - eps, phi));
                updateCamera();
            } else if (isPanning) {
                const panSpeed = span * 0.002;
                const dir = new THREE.Vector3();
                camera.getWorldDirection(dir);
                const up = new THREE.Vector3(0, 1, 0);
                const right = new THREE.Vector3().crossVectors(dir, up).normalize().negate();
                const camUp = new THREE.Vector3().crossVectors(right, dir).normalize();

                center.add(right.multiplyScalar(dx * panSpeed));
                center.add(camUp.multiplyScalar(-dy * panSpeed));
                updateCamera();
            }

            lastX = e.clientX;
            lastY = e.clientY;
        });

        dom.addEventListener("wheel", e => {
            e.preventDefault();
            const factor = e.deltaY > 0 ? 1.1 : 0.9;
            radius *= factor;
            radius = Math.max(span * 0.5, Math.min(span * 5.0, radius));
            updateCamera();
        });

        // ========== 响应窗口大小变化 (Resize) ==========
        function onWindowResize() {
            if (!container) return;

            const newWidth = container.clientWidth;
            const newHeight = container.clientHeight;

            camera.aspect = newWidth / newHeight;
            camera.updateProjectionMatrix();

            renderer.setSize(newWidth, newHeight);
        }

        window.addEventListener('resize', onWindowResize);

        const resizeObserver = new ResizeObserver(() => {
            onWindowResize();
        });
        resizeObserver.observe(container);

        // ========== 动画循环 ==========
        function animate() {
            requestAnimationFrame(animate);
            renderer.render(scene, camera);
        }
        animate();
    }

    // 在两点之间生成一个空心圆柱体（沿两点连线方向）
    // p1, p2: THREE.Vector3
    // radius: 圆柱半径
    function createHollowCylinderBetween(p1, p2, radius) {
        const dir = new THREE.Vector3().subVectors(p2, p1);
        const length = dir.length();
        if (length === 0) return null;

        const mid = new THREE.Vector3().addVectors(p1, p2).multiplyScalar(0.5);

        // CylinderGeometry 默认沿 Y 轴（高度方向）拉伸
        const geometry = new THREE.CylinderGeometry(
            radius,      // top radius
            radius,      // bottom radius
            length,      // height
            12,          // radial segments
            1,           // height segments
            true         // openEnded = true -> 空心（没有上下两个盖子）
        );

        const material = new THREE.MeshBasicMaterial({
            color: 0xff0000
        });

        const mesh = new THREE.Mesh(geometry, material);

        // 1. 放到中点
        mesh.position.copy(mid);

        // 2. 旋转到对准 p1 -> p2 的方向
        const axis = new THREE.Vector3(0, 1, 0); // Cylinder 默认朝向
        const dirNorm = dir.clone().normalize();
        const quaternion = new THREE.Quaternion().setFromUnitVectors(axis, dirNorm);
        mesh.quaternion.copy(quaternion);

        return mesh;
    }

    // 为单个剖面构建一个三维网格平面，并根据几何参数放到正确位置
    function buildSegmentMesh(matrix, geometry, vMin, vMax, bounds) {
        const rows = matrix.length;
        const cols = matrix[0].length;

        const uAxis = (geometry.uAxis && geometry.uAxis.length === cols)
            ? geometry.uAxis
            : Array.from({ length: cols }, (_, i) => i);
        const zAxis = (geometry.zAxis && geometry.zAxis.length === rows)
            ? geometry.zAxis
            : Array.from({ length: rows }, (_, i) => i);

        const phi = geometry.phiRad || 0.0;
        const startX = geometry.startX || 0.0;
        const startY = geometry.startY || 0.0;

        const cosPhi = Math.cos(phi);
        const sinPhi = Math.sin(phi);

        const vertexCount = rows * cols;
        const positions = new Float32Array(vertexCount * 3);
        const colors = new Float32Array(vertexCount * 3);

        let idxV = 0;
        let idxC = 0;
        for (let r = 0; r < rows; r++) {
            const depth = zAxis[r];      // >=0
            const worldY = -depth;       // 深度向下为负

            for (let c = 0; c < cols; c++) {
                const u = uAxis[c];

                // 沿着 Z 字路径的水平位置
                const xHoriz = startX + u * cosPhi;
                const yHoriz = startY + u * sinPhi;

                const worldX = xHoriz;
                const worldZ = yHoriz;

                positions[idxV++] = worldX;
                positions[idxV++] = worldY;
                positions[idxV++] = worldZ;

                // 更新整体包围盒
                if (worldX < bounds.minX) bounds.minX = worldX;
                if (worldX > bounds.maxX) bounds.maxX = worldX;
                if (worldY < bounds.minY) bounds.minY = worldY;
                if (worldY > bounds.maxY) bounds.maxY = worldY;
                if (worldZ < bounds.minZ) bounds.minZ = worldZ;
                if (worldZ > bounds.maxZ) bounds.maxZ = worldZ;

                // 顶点灰度颜色（和 2D 剖面保持一致的风格）
                const v = matrix[r][c];

                let norm = (v - vMin) / (vMax - vMin); // [0,1]
                norm = Math.max(0, Math.min(1, norm));
                norm = Math.pow(norm, 1.2);

                const gray = norm;

                colors[idxC++] = gray;
                colors[idxC++] = gray;
                colors[idxC++] = gray;
            }
        }

        // 每个网格单元两个三角形
        const cellCount = (rows - 1) * (cols - 1);
        const indices = new Uint32Array(cellCount * 6);
        let idxI = 0;
        for (let r = 0; r < rows - 1; r++) {
            for (let c = 0; c < cols - 1; c++) {
                const a = r * cols + c;
                const b = r * cols + (c + 1);
                const c2 = (r + 1) * cols + c;
                const d = (r + 1) * cols + (c + 1);

                // 三角形1: a, c2, b
                indices[idxI++] = a;
                indices[idxI++] = c2;
                indices[idxI++] = b;

                // 三角形2: b, c2, d
                indices[idxI++] = b;
                indices[idxI++] = c2;
                indices[idxI++] = d;
            }
        }

        const geom = new THREE.BufferGeometry();
        geom.setAttribute("position", new THREE.BufferAttribute(positions, 3));
        geom.setAttribute("color", new THREE.BufferAttribute(colors, 3));
        geom.setIndex(new THREE.BufferAttribute(indices, 1));

        // MeshBasicMaterial，不受光照影响，正反两面一样亮
        const material = new THREE.MeshBasicMaterial({
            vertexColors: true,
            side: THREE.DoubleSide,
            fog: false,
            toneMapped: false
        });

        const mesh = new THREE.Mesh(geom, material);
        console.log("GPR mesh material type =", mesh.material.type);
        return mesh;
    }

    // 在场景中添加一个三维坐标系：
    // x (m)   : 沿电缆方向
    // y (m)   : 横向偏移
    // z (m,down) : 深度，向下为正（从 0 到 maxDepth）
    function addAxes(scene, bounds, maxDepth) {
        if (!isFinite(maxDepth) || maxDepth <= 0) return;

        const axisGroup = new THREE.Group();
        scene.add(axisGroup);

        const xLen = bounds.maxX - bounds.minX;   // 沿电缆方向长度（m）
        const yLen = bounds.maxZ - bounds.minZ;   // 横向宽度（m）
        const zLen = maxDepth;                    // 最大深度（m）

        const span = Math.max(xLen, yLen, zLen) || 1.0;
        const tickSize = span * 0.03;
        const labelSize = span * 0.06;
        const nTicks = 5;

        // 顶部原点（深度 0）
        const originTop = new THREE.Vector3(bounds.minX, 0, bounds.minZ);
        // 底部原点（最大深度）
        const originBottom = new THREE.Vector3(bounds.minX, -zLen, bounds.minZ);

        function axisLine(start, end) {
            const geom = new THREE.BufferGeometry().setFromPoints([start, end]);
            const mat = new THREE.LineBasicMaterial({ color: 0x000000 });
            return new THREE.Line(geom, mat);
        }

        // ================= Z 轴：深度（0 -> maxDepth，向下为正）=================
        const zEnd = originBottom.clone();
        axisGroup.add(axisLine(originTop, zEnd));

        for (let i = 0; i <= nTicks; i++) {
            const d = (zLen / nTicks) * i; // 深度值
            const pos = originTop.clone().add(new THREE.Vector3(0, -d, 0));

            const tickStart = pos.clone().add(new THREE.Vector3(-tickSize * 0.5, 0, 0));
            const tickEnd = pos.clone().add(new THREE.Vector3(tickSize * 0.5, 0, 0));
            axisGroup.add(axisLine(tickStart, tickEnd));

            const label = makeTextSprite(d.toFixed(1));
            label.scale.set(labelSize, labelSize, 1);
            label.position.copy(pos).add(new THREE.Vector3(0, 0, -tickSize * 2.0));
            axisGroup.add(label);
        }

        const zLabel = makeTextSprite("z (m, down)");
        zLabel.scale.set(labelSize * 1.2, labelSize * 1.2, 1);
        zLabel.position.copy(zEnd).add(new THREE.Vector3(0, 0, -tickSize * 3.0));
        axisGroup.add(zLabel);

        // ================= Y 轴：横向偏移，从 Z 轴终点（底部）开始 =================
        const yEnd = originBottom.clone().add(new THREE.Vector3(0, 0, yLen));
        axisGroup.add(axisLine(originBottom, yEnd));

        for (let i = 0; i <= nTicks; i++) {
            const t = (yLen / nTicks) * i;
            const val = bounds.minZ + t;  // 实际偏移（m）
            const pos = originBottom.clone().add(new THREE.Vector3(0, 0, t));

            const tickStart = pos.clone().add(new THREE.Vector3(-tickSize * 0.5, 0, 0));
            const tickEnd = pos.clone().add(new THREE.Vector3(tickSize * 0.5, 0, 0));
            axisGroup.add(axisLine(tickStart, tickEnd));

            const label = makeTextSprite(val.toFixed(1));
            label.scale.set(labelSize, labelSize, 1);
            label.position.copy(pos).add(new THREE.Vector3(0, -tickSize * 1.5, 0));
            axisGroup.add(label);
        }

        const yLabel = makeTextSprite("y (m)");
        yLabel.scale.set(labelSize * 1.2, labelSize * 1.2, 1);
        yLabel.position.copy(yEnd).add(new THREE.Vector3(0, -tickSize * 2.0, labelSize * 0.8));
        axisGroup.add(yLabel);

        // ================= X 轴：以 “Y 轴终点” 作为起点 =================
        const originX = yEnd.clone();  // ★ 这里：X 轴起点 = Y 轴终点
        const xEnd = originX.clone().add(new THREE.Vector3(xLen, 0, 0));
        axisGroup.add(axisLine(originX, xEnd));

        for (let i = 0; i <= nTicks; i++) {
            const t = (xLen / nTicks) * i;
            const pos = originX.clone().add(new THREE.Vector3(t, 0, 0));

            const tickStart = pos.clone().add(new THREE.Vector3(0, 0, -tickSize * 0.5));
            const tickEnd = pos.clone().add(new THREE.Vector3(0, 0, tickSize * 0.5));
            axisGroup.add(axisLine(tickStart, tickEnd));

            const label = makeTextSprite(t.toFixed(1));
            label.scale.set(labelSize, labelSize, 1);
            label.position.copy(pos).add(new THREE.Vector3(0, -tickSize * 1.5, 0));
            axisGroup.add(label);
        }

        const xLabel = makeTextSprite("x (m)");
        xLabel.scale.set(labelSize * 1.2, labelSize * 1.2, 1);
        xLabel.position.copy(xEnd).add(new THREE.Vector3(labelSize * 0.8, -tickSize * 2.0, 0));
        axisGroup.add(xLabel);
    }

    // 用 Canvas 生成一个简单的文字 Sprite
    function makeTextSprite(text) {
        const canvas = document.createElement("canvas");
        const size = 256;
        canvas.width = size;
        canvas.height = size;
        const ctx = canvas.getContext("2d");

        ctx.clearRect(0, 0, size, size);
        ctx.fillStyle = "rgba(255,255,255,0)"; // 透明背景
        ctx.fillRect(0, 0, size, size);
        ctx.font = "72px Arial";
        ctx.fillStyle = "#000000";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(text, size / 2, size / 2);

        const texture = new THREE.CanvasTexture(canvas);
        texture.needsUpdate = true;

        const material = new THREE.SpriteMaterial({
            map: texture,
            transparent: true
        });

        const sprite = new THREE.Sprite(material);
        return sprite;
    }

})();
