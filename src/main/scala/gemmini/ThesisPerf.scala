package gemmini

import chisel3._
import chisel3.util._
import chisel3.util.experimental.BoringUtils
import org.chipsalliance.cde.config.{Field, Parameters}

/** Simulation instrumentation only. No register interface or instruction is added.
  * The ordinary board configs leave this key false and elaborate no monitors.
  * Exactly one Gemmini is supported by the named cross-module observation taps.
  */
case object GemminiThesisPerfKey extends Field[Boolean](false)

class ThesisPerfMonitor(owner: String, keys: Seq[String]) extends Module {
  require(keys.nonEmpty && keys.distinct.size == keys.size)
  val io = IO(new Bundle {
    val begin = Input(Bool())
    val end = Input(Bool())
    val tag = Input(UInt(32.W))
    val increment = Input(Vec(keys.size, UInt(64.W)))
  })
  val active = RegInit(false.B)
  val tag = RegInit(0.U(32.W))
  val cycles = RegInit(0.U(64.W))
  val counts = RegInit(VecInit(Seq.fill(keys.size)(0.U(64.W))))
  assert(!(io.begin && io.end), "Thesis counter begin/end collision")
  when(io.begin) {
    assert(!active, "Thesis counter nested window")
    active := true.B
    tag := io.tag
    cycles := 0.U
    counts.foreach(_ := 0.U)
  }.elsewhen(io.end) {
    assert(active && tag === io.tag, "Thesis counter unmatched end")
    // Count cycles strictly between the begin and end handshakes. Neither
    // boundary cycle is included. Counts and cycle denominator share a window.
    printf(s"THESIS_METRIC owner=$owner key=cycles id=%d value=%d\n", tag, cycles)
    keys.zip(counts).foreach { case (key, value) =>
      printf(s"THESIS_METRIC owner=$owner key=$key id=%d value=%d\n", tag, value)
    }
    active := false.B
  }.elsewhen(active) {
    assert(!cycles.andR, "Thesis cycle counter overflow")
    cycles := cycles + 1.U
    (counts zip io.increment).foreach { case (count, increment) =>
      val sum = count +& increment
      assert(!sum(64), "Thesis event counter overflow")
      count := sum(63, 0)
    }
  }
}

object ThesisPerf {
  val Magic: BigInt = BigInt("5448504300000000", 16)
  private val prefix = "gemmini_thesis_perf_"
  def enabled(implicit p: Parameters): Boolean = p(GemminiThesisPerfKey)
  def source(name: String, value: Data): Unit = {
    // CIRCT wiring annotations require a wire/register/port, not a subfield
    // expression or a combinational node. Preserve the observation wire.
    val observed = Wire(chiselTypeOf(value))
    observed := value
    dontTouch(observed)
    BoringUtils.addSource(observed, prefix + name)
  }
  def bool(name: String): Bool = {
    val result = WireDefault(false.B)
    BoringUtils.addSink(result, prefix + name)
    result
  }
  def tag(): UInt = {
    val result = WireDefault(0.U(32.W))
    BoringUtils.addSink(result, prefix + "tag")
    result
  }
  def attach(owner: String, increments: Seq[(String, UInt)]): Unit = {
    val monitor = Module(new ThesisPerfMonitor(owner, increments.map(_._1)))
    monitor.io.begin := bool("begin")
    monitor.io.end := bool("end")
    monitor.io.tag := tag()
    (monitor.io.increment zip increments).foreach { case (port, (_, value)) => port := value }
  }
  def event(value: Bool): UInt = value.asUInt
}
