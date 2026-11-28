package gemmini

import chisel3._
import chisel3.util._

/** One scaled fragment, wholly contained in one DIM-wide SPAD row.
  * row is a linear SPAD row index, not a DRAM address or a byte address.
  */
class ExactGatherSpadFragment(blockSize: Int, addressBits: Int, tagBits: Int) extends Bundle {
  val row = UInt(addressBits.W)
  val lane = UInt(16.W)
  val cols = UInt(16.W)
  val data = UInt((blockSize * 8).W)
  val tag = UInt(tagBits.W)
}

class ExactGatherSpadWrite(blockSize: Int, banks: Int, bankRows: Int, tagBits: Int) extends Bundle {
  val bank = UInt(log2Ceil(banks).max(1).W)
  val row = UInt(log2Ceil(bankRows).max(1).W)
  val data = UInt((blockSize * 8).W)
  val mask = UInt(blockSize.W)
  val tag = UInt(tagBits.W)
}

/** Registered byte-masked SPAD write adapter. Ownership of a DMA metadata slot
  * ends only on out.fire, never on in.fire. The caller must not reuse that slot
  * while its write remains queued or backpressured.
  */
class ExactGatherSpadWriter(blockSize: Int, banks: Int, bankRows: Int,
    addressBits: Int, tagBits: Int) extends Module {
  require(blockSize >= 2 && bankRows >= 2 && isPow2(blockSize) && isPow2(banks) && isPow2(bankRows))
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(new ExactGatherSpadFragment(blockSize, addressBits, tagBits)))
    val out = Decoupled(new ExactGatherSpadWrite(blockSize, banks, bankRows, tagBits))
    val busy = Output(Bool())
    val accepted = Output(UInt(32.W))
    val committed = Output(UInt(32.W))
    val blockedCycles = Output(UInt(32.W))
    val stalled = Output(Bool())
  })
  // The register boundary keeps the scale/shift path out of SPAD arbitration.
  val writes = Module(new Queue(new ExactGatherSpadWrite(blockSize, banks, bankRows, tagBits), 2))
  writes.io.enq.valid := io.in.valid
  io.in.ready := writes.io.enq.ready
  val lane = io.in.bits.lane(log2Ceil(blockSize)-1, 0)
  val count = io.in.bits.cols(log2Ceil(blockSize), 0)
  val byteMask = ((1.U((blockSize+1).W) << count) - 1.U)(blockSize-1, 0)
  writes.io.enq.bits.bank := io.in.bits.row >> log2Ceil(bankRows)
  writes.io.enq.bits.row := io.in.bits.row(log2Ceil(bankRows)-1, 0)
  writes.io.enq.bits.data := (io.in.bits.data << (lane << 3))(blockSize*8-1, 0)
  writes.io.enq.bits.mask := (byteMask << lane)(blockSize-1, 0)
  writes.io.enq.bits.tag := io.in.bits.tag
  io.out <> writes.io.deq
  io.busy := writes.io.deq.valid
  when (io.in.fire) {
    assert(io.in.bits.row < (banks * bankRows).U, "Gather SPAD destination row is out of range")
    assert(io.in.bits.cols =/= 0.U && io.in.bits.lane < blockSize.U &&
      io.in.bits.lane +& io.in.bits.cols <= blockSize.U,
      "Gather SPAD fragment crosses a row boundary")
  }
  val accepted = RegInit(0.U(32.W))
  val committed = RegInit(0.U(32.W))
  val blocked = RegInit(0.U(32.W))
  val stalled = RegInit(false.B)
  when (io.in.fire) { accepted := accepted + 1.U }
  when (io.out.fire) { committed := committed + 1.U }
  when (io.out.valid && !io.out.ready) {
    when (!blocked.andR) { blocked := blocked + 1.U }
    when (blocked >= ((1 << 20)-1).U) { stalled := true.B }
  }.otherwise { blocked := 0.U }
  io.accepted := accepted
  io.committed := committed
  io.blockedCycles := blocked
  io.stalled := stalled
  // These are observability anchors for a later ILA, not CPU-readable CSRs.
  dontTouch(io.accepted); dontTouch(io.committed)
  dontTouch(io.blockedCycles); dontTouch(io.stalled)
}

/** Normal EX/MVIN/zero writes keep their original priority. Arbitration is
  * shared by production Scratchpad and the module test, including ready.
  */
class ExactGatherSpadWriteArbiter(blockSize: Int, banks: Int, bankRows: Int,
    tagBits: Int) extends Module {
  val io = IO(new Bundle {
    val normal = Flipped(Vec(banks, new ScratchpadWriteIO(bankRows, blockSize*8, blockSize)))
    val gather = Flipped(Decoupled(new ExactGatherSpadWrite(blockSize, banks, bankRows, tagBits)))
    val bank = Vec(banks, new ScratchpadWriteIO(bankRows, blockSize*8, blockSize))
  })
  io.gather.ready := false.B
  for (i <- 0 until banks) {
    val selected = io.gather.bits.bank === i.U
    io.normal(i).ready := io.bank(i).ready
    io.bank(i).valid := io.normal(i).valid || (io.gather.valid && selected)
    io.bank(i).addr := Mux(io.normal(i).valid, io.normal(i).addr, io.gather.bits.row)
    io.bank(i).data := Mux(io.normal(i).valid, io.normal(i).data, io.gather.bits.data)
    io.bank(i).mask := Mux(io.normal(i).valid, io.normal(i).mask.asUInt,
      io.gather.bits.mask).asBools
    when (selected) {
      io.gather.ready := io.bank(i).ready && !io.normal(i).valid
    }
  }
}
