# 双工位冲压采集器仿真网页环境
# 含 Icarus Verilog（仿真）、Yosys（综合/锁存器检查）、Python3（零依赖网页）
FROM debian:bookworm-slim

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        iverilog \
        yosys \
        python3 \
        ca-certificates && \
    rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY . /app

# 仿真产物输出目录
RUN mkdir -p /app/sim/out && chmod -R a+rwX /app

EXPOSE 8000

# 容器内 iverilog 在标准 PATH，无需 -B；IVL_BASE 留空即可
ENV PYTHONUNBUFFERED=1
CMD ["python3", "-I", "web/app.py", "--host", "0.0.0.0", "--port", "8000"]
