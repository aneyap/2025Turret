// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.team6560.frc2025.subsystems;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.team6560.frc2025.Constants.ShooterConstants;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.PWM;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class shooter extends SubsystemBase {
   // Hardware
   private final TalonFX m_leftFlywheel;
   private final TalonFX m_rightFlywheel;
   private final TalonFX m_hoodMotor; 
   
   // Target values
   private double targetRPM = ShooterConstants.IDLE_RPM;
   private double targetHoodAngle = 0;
   
   // Control request
   private final VelocityVoltage velocityControl = new VelocityVoltage(0);
     private final PositionVoltage positionControl = new PositionVoltage(0);
   
   // Linear regression coefficients (calculated once at startup)
   private final RegressionCoefficients rpmRegression;
   private final RegressionCoefficients hoodRegression;
   
   // Network Tables
   private final NetworkTable ntTable = NetworkTableInstance.getDefault().getTable("Shooter");
   private final NetworkTableEntry ntActualRPM = ntTable.getEntry("Actual RPM");
   private final NetworkTableEntry ntTargetRPM = ntTable.getEntry("Target RPM");
   private final NetworkTableEntry ntTargetHood = ntTable.getEntry("Target Hood");
   private final NetworkTableEntry ntActualHood = ntTable.getEntry("Actual Hood");
   private final NetworkTableEntry ntDistance = ntTable.getEntry("Distance");
   
   private final NetworkTable ntLimelight = NetworkTableInstance.getDefault().getTable("limelight");
  /** Creates a new shooter. */
  public shooter() {
     // Initialize flywheel motors
     this.m_leftFlywheel = new TalonFX(ShooterConstants.FLYWHEEL_LEFT_ID, "Canivore");
     this.m_rightFlywheel = new TalonFX(ShooterConstants.FLYWHEEL_RIGHT_ID, "Canivore");
     
     // Initialize hood motor
     this.m_hoodMotor = new TalonFX(ShooterConstants.HOOD_MOTOR_ID, "Canivore");
     
     // Calculate linear regression coefficients from lookup tables
     this.rpmRegression = calculateLinearRegression(
         ShooterConstants.DISTANCE_TABLE,
         ShooterConstants.RPM_TABLE
     );
     this.hoodRegression = calculateLinearRegression(
         ShooterConstants.DISTANCE_TABLE,
         ShooterConstants.HOOD_TABLE
     );
     
     // Print regression results for verification
     System.out.println("=== Shooter Linear Regression ===");
     System.out.println("RPM: y = " + rpmRegression.slope + "x + " + rpmRegression.intercept);
     System.out.println("Hood: y = " + hoodRegression.slope + "x + " + hoodRegression.intercept);
     
     // Configure flywheel PID
     Slot0Configs flywheelPID = new Slot0Configs();
     flywheelPID.kP = 0.225;
     flywheelPID.kI = 0.00001;
     flywheelPID.kD = 0.0;
     flywheelPID.kV = 0.12;

     // Configure hood PID (position control)
     Slot0Configs hoodPID = new Slot0Configs();
     hoodPID.kP = 0.5;   
     hoodPID.kI = 0.0;
     hoodPID.kD = 0.0;
     hoodPID.kG = 0.2;   // Gravity compensation
     
      // Left flywheel 
        TalonFXConfiguration configLeft = new TalonFXConfiguration();
        configLeft.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        configLeft.CurrentLimits.SupplyCurrentLimit = 40;
        configLeft.CurrentLimits.SupplyCurrentLimitEnable = true;
        m_leftFlywheel.getConfigurator().apply(configLeft.withSlot0(flywheelPID));
        
        // Right flywheel 
        TalonFXConfiguration configRight = new TalonFXConfiguration();
        configRight.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        configRight.CurrentLimits.SupplyCurrentLimit = 40;
        configRight.CurrentLimits.SupplyCurrentLimitEnable = true;
        configRight.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        m_rightFlywheel.getConfigurator().apply(configRight.withSlot0(flywheelPID));
        
        // Hood motor - 
        TalonFXConfiguration configHood = new TalonFXConfiguration();
        configHood.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        configHood.CurrentLimits.SupplyCurrentLimit = 20;
        configHood.CurrentLimits.SupplyCurrentLimitEnable = true;
        
        
        configHood.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        configHood.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ShooterConstants.HOOD_MAX_ANGLE / ShooterConstants.HOOD_GEAR_RATIO;
        configHood.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        configHood.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ShooterConstants.HOOD_MIN_ANGLE / ShooterConstants.HOOD_GEAR_RATIO;
     
     // Initialize network tables
     ntActualRPM.setDouble(0.0);
     ntTargetRPM.setDouble(ShooterConstants.IDLE_RPM);
     ntActualHood.setDouble(0.0);
     ntTargetHood.setDouble(0.0);
     ntDistance.setDouble(0.0);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    updateNTTable();
        
    // Set hood position (convert degrees to motor rotations)
    double hoodRotations = targetHoodAngle / ShooterConstants.HOOD_GEAR_RATIO;
    m_hoodMotor.setControl(positionControl.withPosition(hoodRotations));
    
    
    // Set flywheel velocities (convert RPM to rotations per second)
    double targetRotationsPerSecond = targetRPM / 60.0;
    m_leftFlywheel.setControl(velocityControl.withVelocity(targetRotationsPerSecond));
    m_rightFlywheel.setControl(velocityControl.withVelocity(targetRotationsPerSecond));
}

public void updateNTTable() {
    ntActualRPM.setDouble(getFlywheelRPM());
    ntTargetRPM.setDouble(this.targetRPM);
    ntTargetHood.setDouble(this.targetHoodAngle);
  }
  /**
     * Aim shooter using limelight
     * Calculates diagonal distance from tx and ty, uses linear regression
     */
    public void aimShooter() {
      // Get limelight values
      double tx = ntLimelight.getEntry("tx").getDouble(0);
      double ty = ntLimelight.getEntry("ty").getDouble(0);
      
      // Calculate diagonal distance to target
      double distance = calculateDiagonalDistance(tx, ty);
      ntDistance.setDouble(distance);
      
      // Use linear regression to get shooter values
      this.targetRPM = predictValue(rpmRegression, distance);
      this.targetHoodAngle = predictValue(hoodRegression, distance);
  }
  
  /**
   * Calculate diagonal distance to target using both tx and ty
   * Uses official Limelight formula for ty, then accounts for tx offset
   */
  private double calculateDiagonalDistance(double tx, double ty) {
      // Step 1: Calculate straight-line distance using ty (Limelight docs formula)
      double h1 = ShooterConstants.LIMELIGHT_HEIGHT;
      double h2 = ShooterConstants.TARGET_HEIGHT;
      double a1 = ShooterConstants.LIMELIGHT_ANGLE;
      
      double angleToGoalDegrees = a1 + ty;
      double angleToGoalRadians = Math.toRadians(angleToGoalDegrees);
      
      // Straight-line distance (forward distance)
      double straightDistance = (h2 - h1) / Math.tan(angleToGoalRadians);
      
      // Step 2: Account for horizontal offset (tx)
      // If robot is off-center, actual distance is longer
      double txRadians = Math.toRadians(tx);
      double horizontalOffset = straightDistance * Math.tan(txRadians);
      
      // Step 3: Calculate diagonal distance (Pythagorean theorem)
      double diagonalDistance = Math.sqrt(
          straightDistance * straightDistance + 
          horizontalOffset * horizontalOffset
      );
      
      return diagonalDistance;
  }
  
  /**
   * Calculate linear regression coefficients (y = mx + b)
   * Uses least squares method to find best-fit line
   */
  private RegressionCoefficients calculateLinearRegression(double[] x, double[] y) {
      int n = x.length;
      
      // Calculate means
      double sumX = 0;
      double sumY = 0;
      for (int i = 0; i < n; i++) {
          sumX += x[i];
          sumY += y[i];
      }
      double meanX = sumX / n;
      double meanY = sumY / n;
      
      // Calculate slope (m) using least squares formula
      double numerator = 0;
      double denominator = 0;
      for (int i = 0; i < n; i++) {
          numerator += (x[i] - meanX) * (y[i] - meanY);
          denominator += (x[i] - meanX) * (x[i] - meanX);
      }
      double slope = numerator / denominator;
      
      // Calculate intercept (b)
      double intercept = meanY - slope * meanX;
      
      // Calculate R-squared (how good the fit is)
      double ssTotal = 0;
      double ssResidual = 0;
      for (int i = 0; i < n; i++) {
          double predicted = slope * x[i] + intercept;
          ssTotal += (y[i] - meanY) * (y[i] - meanY);
          ssResidual += (y[i] - predicted) * (y[i] - predicted);
      }
      double rSquared = 1 - (ssResidual / ssTotal);
      
      return new RegressionCoefficients(slope, intercept, rSquared);
  }
  
  /**
   * Predict y value using linear regression: y = mx + b
   */
  private double predictValue(RegressionCoefficients coeffs, double x) {
      return coeffs.slope * x + coeffs.intercept;
  }

  /**
     * Zero the hood encoder (call when hood is at known position)
     */
    public void zeroHood() {
      m_hoodMotor.setPosition(0);
  }
  
  /**
   * Set shooter to idle speed
   */
  public void setIdle() {
      this.targetRPM = ShooterConstants.IDLE_RPM;
      this.targetHoodAngle = ShooterConstants.HOOD_IDLE_ANGLE;
  }
  
  /**
   * Manually set flywheel RPM
   */
  public void setFlywheelRPM(double rpm) {
      this.targetRPM = rpm;
  }
  
  
  public void setHoodAngle(double angleDegrees) {
      this.targetHoodAngle = angleDegrees;
  }

  
  
  /**
   * Stop all motors
   */
  public void stopMotors() {
    m_leftFlywheel.stopMotor();
    m_rightFlywheel.stopMotor();
    m_hoodMotor.stopMotor();
    this.targetRPM = 0;
}
  
  /**
   * Get current flywheel RPM
   */
  public double getFlywheelRPM() {
      double rotationsPerSecond = m_leftFlywheel.getVelocity().getValueAsDouble();
      return rotationsPerSecond * 60.0;
  }
  
  // Get current hood angle (degrees)
 public double getHoodAngle() {
     double rotations = m_hoodMotor.getPosition().getValueAsDouble();
     return rotations * ShooterConstants.HOOD_GEAR_RATIO;
 }
  /**
   * Check if shooter is at target speed
   */
  public boolean isAtTargetSpeed() {
      double error = Math.abs(getFlywheelRPM() - targetRPM);
      return error < ShooterConstants.RPM_TOLERANCE;
  }

  /**
     * Check if hood is at target angle
     */
    public boolean isHoodAtTarget() {
      double hoodError = Math.abs(getHoodAngle() - targetHoodAngle);
      return hoodError < ShooterConstants.HOOD_TOLERANCE;
  }
  
  /**
   * Check if limelight has target
   */
  public boolean hasTarget() {
      return ntLimelight.getEntry("tv").getDouble(0) > 0.5;
  }
  
  /**
     * Check if shooter is ready to go pew pew 
     */
    public boolean isReady() {
      return hasTarget() && isAtTargetSpeed() && isHoodAtTarget();
  }
  
  /**
   * Get regression quality (R²)
   * 1.0 = perfect fit, 0.0 = no correlation
   */
  public double getRPMRegressionQuality() {
      return rpmRegression.rSquared;
  }
  
  public double getHoodRegressionQuality() {
      return hoodRegression.rSquared;
  }
  
  // Helper class for regression results
  private static class RegressionCoefficients {
      public final double slope;      // m in y = mx + b
      public final double intercept;  // b in y = mx + b
      public final double rSquared;   // Quality metric (0-1)
      
      public RegressionCoefficients(double slope, double intercept, double rSquared) {
          this.slope = slope;
          this.intercept = intercept;
          this.rSquared = rSquared;
      }
  }
}
